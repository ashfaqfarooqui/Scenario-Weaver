//! Z3 constraint encoder
//!
//! `GenericEncoder` is a delegating façade over the coordinate-specific encoders
//! (`CartesianEncoder`/`BicycleEncoder`, via the `CoordinateEncoder` trait): variable
//! creation, kinematics, and the coordinate-specific constraints all go through it. This
//! file also keeps a handful of items shared by more than one of the modules split
//! out of it — `encode_ttc_constraint` (the encoder-side TTC lowering; the near-duplicate
//! in the validator lives in `src/scenario/metrics.rs`), `directed_conflict`/
//! `encode_approaching`/`DirectedConflict` (used by both `src/ltl/encode.rs`'s
//! `Approaching` proposition and `src/solver/objectives.rs`'s optimizer
//! objectives), and the `METRIC_TOL`/`TTC_CLOSING_SPEED_EPSILON` tolerances the encoder,
//! `src/ltl/encode.rs` and `src/scenario/metrics.rs` all have to agree on.

use std::collections::BTreeMap;

use z3::ast::{Bool, Int, Real};
use z3::SatResult;

use crate::dsl::types::{CoordinateSystem, ScenarioSpec};
use crate::road::{LaneGraph, PairRelation, PathId, STRAIGHT_PATH};
use crate::solver::backend::{SolverBackend, Z3Backend};
use crate::solver::coordinate_encoder::CoordinateEncoder;
use crate::solver::encoder_utils::{encode_same_lane_constraint, real_from_f64};
use crate::solver::encoders::bicycle::BicycleEncoder;
use crate::solver::encoders::cartesian::CartesianEncoder;
/// Width, in metres, of the sidewalk strip on either side of the drivable road surface.
///
/// `OnSidewalk` (below) bounds the pedestrian half-plane to this strip rather than leaving
/// it unbounded, and `src/scenario/xodr_exporter.rs` emits a matching `LaneType::Sidewalk`
/// of this width so the two agree. 2.0 m is a conventional urban sidewalk width and
/// comfortably covers the corpus's measured excursions (pedestrian_running/pedestrian_crossing
/// ~2.0 m; pedestrian_wide_road ~0.44 m).
// Not API (D7): `pub` and hidden only for the test oracle. Users:
// `tests/common/invariants.rs` (`check_containment`, `check_pedestrian_crossing_liveness`)
// and `tests/pedestrian_physics_test.rs` (`test_pedestrian_arrives_and_settles_on_the_far_kerb`,
// `test_crossing_direction_and_walking_mode_are_honoured`).
#[doc(hidden)]
pub const SIDEWALK_WIDTH: f64 = 2.0;

/// The path of each actor of `spec`, by actor id. Stage 1 has only the straight road, thus
/// each actor is on its one path, [`STRAIGHT_PATH`].
pub(crate) fn actor_paths(spec: &ScenarioSpec) -> BTreeMap<String, PathId> {
    spec.actors
        .iter()
        .map(|a| (a.id.clone(), STRAIGHT_PATH.to_string()))
        .collect()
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
    pub(crate) actor_paths: BTreeMap<String, PathId>,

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
    pub fn with_backend(spec: ScenarioSpec, backend: B) -> Self {
        let horizon = spec.num_time_steps();
        let road = crate::road::straight_graph(&spec);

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
    ) -> anyhow::Result<()> {
        model
            .add_z3_constraints(&self.spec, self, self.coord_encoder.backend(), self.horizon)
            .map_err(|e| anyhow::anyhow!(e))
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
    }

    /// Require every vehicle to actually traverse the scenario.
    ///
    /// The coordinate encoders assert only a sign condition on `vx` (`vx >= 0`
    /// forward, `vx <= 0` backward) and `min_velocity` defaults to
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
    /// dir * (px[horizon] - px[0])  >=  f * v_declared_min * duration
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
    /// `speed_limits`, else `initial_speed.min()` (D6, variant B). The start range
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
    /// `speed.max() + a_along_max * duration >= TERMINAL_SPEED_FRACTION *
    /// speed.min()`, i.e. only when the actor's declared dynamics can reach it
    /// — see the `a_along_max` comment below. Nothing is relaxed for an actor
    /// that *could* hold its speed and simply chose not to; the terminal floor
    /// still applies to that case.
    fn encode_forward_progress(&mut self) {
        use crate::dsl::types::{ActorRole, CoordinateSystem};

        let forward_progress_fraction = self.spec.rules.forward_progress_fraction;
        let terminal_speed_fraction = self.spec.rules.terminal_speed_fraction;

        let duration = self.spec.duration;
        let horizon = self.horizon;
        let coordinate_system = self.spec.coordinate_system;

        let bounds: Vec<(String, f64, Option<f64>)> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
            .filter_map(|a| {
                let dir = f64::from(a.direction);
                // `speed_limits.min()` holds at every step, so it replaces the start
                // range as the base speed of both floors (D6, variant B).
                let floor_speed = a
                    .speed_limits
                    .as_ref()
                    .map_or_else(|| a.initial_speed.min(), |limits| limits.min());
                let displacement_required =
                    forward_progress_fraction * floor_speed * duration * dir;

                // The terminal-speed floor is asserted only where the
                // actor's own declared dynamics can actually meet it. The
                // velocity chain is `v[t+1] = v[t] + a[t]*dt` with
                // `a[t]` in the declared band at every step, so the fastest
                // the actor can be travelling *along its direction of
                // travel* at the horizon is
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
                // `a_along_max` is frame-dependent: Cartesian bounds the
                // world-frame `ax`, so along-track acceleration is `dir * ax`
                // and a backward actor's maximum is `-acceleration.min()`;
                // the bicycle model bounds `a` along the heading already
                // (`speed_v` is an unsigned magnitude, `longitudinal_vel` is
                // `direction * speed_v`), so its maximum is
                // `acceleration.max()` for either direction.
                let a_along_max =
                    if coordinate_system == CoordinateSystem::Bicycle || a.direction >= 0 {
                        a.acceleration.max()
                    } else {
                        -a.acceleration.min()
                    };
                let terminal_speed_required = terminal_speed_fraction * floor_speed;
                let terminal_speed_reachable = a.initial_speed.max() + a_along_max * duration;
                let terminal_bound = (terminal_speed_reachable >= terminal_speed_required)
                    .then_some(terminal_speed_required * dir);

                (floor_speed > 0.0).then(|| (a.id.clone(), displacement_required, terminal_bound))
            })
            .collect();

        for (actor_id, displacement_required, terminal_speed_required) in bounds {
            let start = self.get_s(&actor_id, 0).clone();
            let end = self.get_s(&actor_id, horizon).clone();
            let travelled = &end - &start;
            let displacement_bound = real_from_f64(displacement_required);
            let displacement_constraint = if displacement_required >= 0.0 {
                travelled.ge(&displacement_bound)
            } else {
                travelled.le(&displacement_bound)
            };
            self.coord_encoder
                .backend_mut()
                .assert(&displacement_constraint);

            let Some(terminal_speed_required) = terminal_speed_required else {
                continue;
            };
            let final_vel = self.get_s_dot(&actor_id, horizon).clone();
            let terminal_bound = real_from_f64(terminal_speed_required);
            let terminal_constraint = if terminal_speed_required >= 0.0 {
                final_vel.ge(&terminal_bound)
            } else {
                final_vel.le(&terminal_bound)
            };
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
    /// direction * v_long[t]  >=  min
    /// direction * v_long[t]  <=  max
    /// ```
    ///
    /// Both bounds are constants and `direction` is `±1`, so this is a pair of linear
    /// bounds for each actor and step: QF_LRA, the same as the two floors above.
    ///
    /// The key is opt-in for each actor. A per-step floor on all actors is what
    /// `encode_forward_progress` does not do: a vehicle that brakes to a stop for a
    /// pedestrian is correct driving. The author tells which vehicles are traffic that
    /// holds a speed and which vehicle is under test.
    ///
    /// `get_s_dot` is the signed along-track velocity in both coordinate
    /// systems (Cartesian `vx`; the bicycle model's `longitudinal_vel = direction *
    /// speed_v`). Thus the bound times `direction` does not depend on the frame.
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
                let dir = f64::from(a.direction);
                Some((a.id.clone(), limits.min() * dir, limits.max() * dir))
            })
            .collect();

        for (actor_id, floor, ceiling) in bounds {
            // Signed bounds: for a backward actor the along-track *floor* is an
            // upper bound on a negative `vx`, and the ceiling a lower one, so
            // the pair swaps rather than the comparison flipping.
            let (lower, upper) = if floor <= ceiling {
                (real_from_f64(floor), real_from_f64(ceiling))
            } else {
                (real_from_f64(ceiling), real_from_f64(floor))
            };
            for t in 0..=horizon {
                let vel = self.get_s_dot(&actor_id, t).clone();
                let lower_constraint = vel.ge(&lower);
                let upper_constraint = vel.le(&upper);
                self.coord_encoder.backend_mut().assert(&lower_constraint);
                self.coord_encoder.backend_mut().assert(&upper_constraint);
            }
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

    /// Get Cartesian x position (maps to longitudinal position)
    pub fn get_position_x(&self, actor_id: &str, time: usize) -> &Real {
        self.get_s(actor_id, time)
    }

    /// Get Cartesian x velocity (maps to longitudinal velocity)
    pub fn get_velocity_x(&self, actor_id: &str, time: usize) -> &Real {
        self.get_s_dot(actor_id, time)
    }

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

/// The static part of the guard of a pair atom: how the `s` frame of actor `a` maps onto the
/// `s` frame of actor `b`. [`pair_frame`] reads it from the pair relation of their paths.
///
/// On the straight road each pair is `Parallel { offset: 0 }`. Then [`PairFrame::shift`] and
/// [`PairFrame::and`] give their input back and add no term to the Z3 input.
pub(crate) enum PairFrame {
    /// One shared frame at each step: `s_b = s_a + offset`.
    Parallel { offset: f64 },
    /// A shared frame only after the merge point: `s_b = s_a + offset` when `after` holds.
    Merge { offset: f64, after: Bool },
    /// No shared frame (`Crossing`, `None`). Each pair guard is `false`.
    Disjoint,
}

impl PairFrame {
    /// The `s` of `a` on the frame of `b`: `s_a + offset`. On `Disjoint`, `s_a`, because each
    /// guard is `false` there.
    pub(crate) fn shift(&self, s_a: &Real) -> Real {
        match self {
            PairFrame::Parallel { offset } | PairFrame::Merge { offset, .. } if *offset != 0.0 => {
                s_a + real_from_f64(*offset)
            }
            _ => s_a.clone(),
        }
    }

    /// `frame ∧ atom`: the atom on `Parallel`, `after ∧ atom` on `Merge`, `false` on
    /// `Disjoint`.
    pub(crate) fn and(&self, atom: Bool) -> Bool {
        match self {
            PairFrame::Parallel { .. } => atom,
            PairFrame::Merge { after, .. } => Bool::and(&[after, &atom]),
            PairFrame::Disjoint => Bool::from_bool(false),
        }
    }

    /// `frame ⟹ atom`: the atom on `Parallel`, `after ⟹ atom` on `Merge`, `true` on
    /// `Disjoint`.
    pub(crate) fn implies(&self, atom: Bool) -> Bool {
        match self {
            PairFrame::Parallel { .. } => atom,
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
        Some(PairRelation::Crossing { .. } | PairRelation::None) | None => PairFrame::Disjoint,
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
    frame.and(encode_same_lane_constraint(
        accessor.get_lane_var(a, time),
        accessor.get_lane_var(b, time),
        accessor.get_d(a, time),
        accessor.get_d(b, time),
        accessor.road_graph().band_width(accessor.actor_path(a), 0),
    ))
}

pub(crate) fn encode_ttc_constraint(
    accessor: &dyn EncoderAccessor,
    actor1: &str,
    actor2: &str,
    min_ttc: f64,
    time: usize,
) -> z3::ast::Bool {
    let frame = pair_frame(accessor, actor1, actor2, time);
    // `s1` on the frame of `actor2`.
    let s1 = &frame.shift(accessor.get_s(actor1, time));
    let s2 = accessor.get_s(actor2, time);

    let s_dot1 = accessor.get_s_dot(actor1, time);
    let s_dot2 = accessor.get_s_dot(actor2, time);

    let min_ttc_val = real_from_f64(min_ttc);
    let epsilon = Real::from_rational(1_i64, 100_i64); // 0.01 m/s to avoid division by zero

    // "Same lane" condition for TTC — one predicate, shared with the
    // `DistanceGT` lowering and with `compute_validation_metrics`:
    // `lane1 == lane2 OR |d1 - d2| < lane_width`.
    //
    // The predicate does not special-case direction: it does not use
    // y-proximity for opposite-direction pairs and a bare discrete lane
    // match for same-direction pairs. Such a split would only be safe if
    // `lane` were trustworthy for both, but `lane` is derived from `d`, so
    // the disjunct means something precise for every pair: either the two
    // occupy the same lane strip, or one of them is mid-manoeuvre and they
    // are laterally within a lane width of each other. Both are conflicts.
    //
    // A discrete-lane-only same-direction case would leave the validator
    // stricter than the encoder: with the widened validator predicate,
    // `overtake_left` reports `TTC 0.28 s < 2.00 s` at t=7.5 on a spec that
    // declares min_ttc *enforce* — a violation the encoder must assert
    // against even while the merge happens with the discrete lanes still
    // differing.
    let same_lane = same_lane_guard(accessor, &frame, actor1, actor2, time);

    // Determine who is ahead and who is behind
    // If s1 > s2, then actor1 is ahead (lead), actor2 is behind (follow)
    // If s2 > s1, then actor2 is ahead (lead), actor1 is behind (follow)

    // Case 1: actor1 ahead, actor2 behind, actor2 faster
    // TTC = (s1 - s2) / (s_dot2 - s_dot1)
    let actor1_ahead = s1.gt(s2);
    let actor2_faster = s_dot2.gt(s_dot1);
    let rel_vel_1 = s_dot2 - s_dot1;
    let distance_1 = s1 - s2;
    let collision_possible_1 =
        z3::ast::Bool::and(&[&actor1_ahead, &actor2_faster, &rel_vel_1.gt(&epsilon)]);
    // TTC >= min_ttc means: distance / rel_vel >= min_ttc, i.e.
    // distance >= min_ttc * rel_vel (rel_vel > 0 on this branch).
    //
    // Non-strict for the same reason as `DistanceGT` above:
    // `compute_validation_metrics` calls `ttc < min_ttc` a violation, so
    // safe is `ttc >= min_ttc`, and `Violate` mode — the negation of what
    // the encoder asserts — then means `ttc < min_ttc` strictly rather
    // than the boundary-satisfying `ttc <= min_ttc`. A strict form would
    // wrongly reject `cut_in_left_adversarial_all`, which reports
    // `min_ttc = 3.0` against a threshold of exactly 3.0.
    let ttc_safe_1 = distance_1.ge(&(&min_ttc_val * &rel_vel_1));

    // Case 2: actor2 ahead, actor1 behind, actor1 faster
    // TTC = (s2 - s1) / (s_dot1 - s_dot2)
    let actor2_ahead = s2.gt(s1);
    let actor1_faster = s_dot1.gt(s_dot2);
    let rel_vel_2 = s_dot1 - s_dot2;
    let distance_2 = s2 - s1;
    let collision_possible_2 =
        z3::ast::Bool::and(&[&actor2_ahead, &actor1_faster, &rel_vel_2.gt(&epsilon)]);
    let ttc_safe_2 = distance_2.ge(&(&min_ttc_val * &rel_vel_2));

    // Overall constraint:
    // If same_lane AND collision_possible_1, then ttc_safe_1
    // If same_lane AND collision_possible_2, then ttc_safe_2
    // Otherwise, true (no collision risk)

    let case1 = z3::ast::Bool::and(&[&same_lane, &collision_possible_1]).implies(&ttc_safe_1);
    let case2 = z3::ast::Bool::and(&[&same_lane, &collision_possible_2]).implies(&ttc_safe_2);

    z3::ast::Bool::and(&[&case1, &case2])
}
/// The lane-free half of a directed conflict: `follower` is strictly behind `leader`
/// and gaining on it.
///
/// Two inequalities between existing variables and nothing else — in particular **no
/// `same_lane` disjunction**, which is what makes it cheap enough to assert 101 times.
/// The lane test belongs in the *antecedent* of whatever implication uses this: a
/// disjunction in a consequent Z3 must satisfy is a choice it searches over, one per
/// step, while the same disjunction as a hypothesis is propagation.
/// Measured on `cut_in_left`'s five scenarios against a 15.0 s pre-fix baseline: with
/// `same_lane` in the consequent, 103 s; with the lane match hoisted into the
/// antecedent, 14.1 s.
///
/// Both comparisons are strict, matching `compute_validation_metrics`'s
/// `state1.x > state2.x` and `rel_vel > epsilon` exactly. A non-strict `>=` on the
/// closing floor would let Z3 answer *on* it, which the validator then declines to
/// measure — the same enforce-one-thing/report-another boundary mismatch that
/// `DistanceGT` and `METRIC_TOL` document elsewhere.
pub(crate) fn encode_approaching(
    accessor: &dyn EncoderAccessor,
    follower: &str,
    leader: &str,
    time: usize,
) -> Bool {
    let frame = pair_frame(accessor, follower, leader, time);
    let s_follow = frame.shift(accessor.get_s(follower, time));
    let s_lead = accessor.get_s(leader, time);
    let closing = accessor.get_s_dot(follower, time) - accessor.get_s_dot(leader, time);

    frame.and(Bool::and(&[
        &s_lead.gt(&s_follow),
        &closing.gt(real_from_f64(TTC_CLOSING_SPEED_EPSILON)),
    ]))
}
/// The single directed conflict `follower` → `leader` at step `time`.
///
/// This is the one place the "a TTC exists here" predicate is built, and it is the
/// encoder-side twin of the TTC block in `compute_validation_metrics`: the same
/// "same lane" test ([`encode_same_lane_constraint`] — discrete lane match *or*
/// lateral overlap), the same requirement that the follower be strictly behind, and
/// the same closing-speed floor. Both [`Self::collect_directed_conflicts`] (the
/// optimizer objectives) and the `Converging` proposition go through
/// it, so an objective, an assertion and a reported metric cannot drift apart.
///
/// Every term is a difference of existing variables — no products, so QF_LRA.
pub(crate) fn directed_conflict(
    accessor: &dyn EncoderAccessor,
    follower: &str,
    leader: &str,
    time: usize,
) -> DirectedConflict {
    let frame = pair_frame(accessor, follower, leader, time);
    let same_lane = same_lane_guard(accessor, &frame, follower, leader, time);

    let s_follow = frame.shift(accessor.get_s(follower, time));
    let s_lead = accessor.get_s(leader, time);
    let gap = s_lead - &s_follow;
    let closing = accessor.get_s_dot(follower, time) - accessor.get_s_dot(leader, time);

    let approaching = encode_approaching(accessor, follower, leader, time);
    let guard = Bool::and(&[&same_lane, &approaching]);

    DirectedConflict {
        guard,
        gap,
        closing,
    }
}
/// Closing-speed floor, in m/s, below which a pair is not treated as approaching.
///
/// `pair_step_metrics` (`src/scenario/metrics.rs`) uses this constant for the validator and
/// for the GIF overlay. The objective must define TTC over exactly the states
/// the validator then measures it on, or the tool optimises one quantity and reports
/// another.
pub(crate) const TTC_CLOSING_SPEED_EPSILON: f64 = 0.01;

/// One directed conflict: actor `follow` is behind actor `lead`, in the same lane, and
/// gaining on it.
///
/// `gap` and `closing` are only meaningful under `guard`; outside it the pair contributes
/// no TTC at all, exactly as in `compute_validation_metrics`.
pub(crate) struct DirectedConflict {
    /// `same_lane ∧ px_lead > px_follow ∧ (vx_follow - vx_lead) ≥ ε`
    pub(crate) guard: Bool,
    /// `px_lead - px_follow` — positive under `guard`
    pub(crate) gap: Real,
    /// `vx_follow - vx_lead` — at least `ε` under `guard`
    pub(crate) closing: Real,
}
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
        ActorRole, ActorSpec, LaneChangeConfig, LaneChangeDirection, ScenarioType, ValueOrRange,
    };
    use crate::ltl::formula::LTLFormula;
    use crate::solver::backend::SolverBackend;
    use crate::solver::encoder_utils::extract_real;
    use crate::solver::multi_solve::test_support::{encoder_with_formula, standard_encoder};
    use crate::test_support::{
        actor, cut_in_left_spec, road, spec, two_actor_diff_lane_spec, two_actor_same_lane_spec,
    };

    use z3::Config;

    /// Cartesian's `get_s_dot` returns a signed velocity
    /// (`velocities_x`, `cartesian.rs:768`); Bicycle's returns `speed_v`, which
    /// `bicycle.rs:1098` documents as non-negative and direction-locked. For a
    /// `direction: 1` actor the two coincide, which is exactly why the two
    /// shipped bicycle examples (`bicycle_lane_change.yaml`,
    /// `cut_in_right_bicycle.yaml`, both `direction: 1` throughout) never
    /// caught the divergence. This builds the *same* head-on situation — ego
    /// forward, npc oncoming (`direction: -1`), same lane slot so `same_lane`
    /// holds trivially — under both coordinate systems and checks that
    /// `get_s_dot` agrees on the closing speed, `|vx_ego - vx_npc|`.
    /// Physically that closing speed is `v_ego + v_npc` (they approach each
    /// other), which is what the signed cartesian encoder gives; the bicycle
    /// encoder must give the same number once its accessor returns a signed
    /// velocity too.
    fn oncoming_spec(coord: crate::dsl::types::CoordinateSystem) -> ScenarioSpec {
        let mut spec = two_actor_same_lane_spec();
        spec.coordinate_system = coord;
        spec.actors[0].initial_speed = ValueOrRange::Value(10.0);
        spec.actors[0].direction = 1;
        spec.actors[1].initial_speed = ValueOrRange::Value(8.0);
        spec.actors[1].direction = -1;
        spec.actors[1].position = ValueOrRange::Value(100.0);
        spec
    }

    /// `|vx_ego(0) - vx_npc(0)|` as reported through the `get_s_dot`
    /// accessor, for the [`oncoming_spec`] built under `coord`.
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
            let ego_v = extract_real(&model, encoder.get_s_dot("ego", 0)).unwrap();
            let npc_v = extract_real(&model, encoder.get_s_dot("npc", 0)).unwrap();
            closing = Some((ego_v - npc_v).abs());
        });
        closing.unwrap()
    }

    fn backward_lane_change_spec(coord: crate::dsl::types::CoordinateSystem) -> ScenarioSpec {
        let params = || {
            Some(crate::dsl::types::BicycleParams {
                wheelbase: 2.7,
                max_steering_angle: 0.5,
                max_steering_rate: 0.5,
            })
        };
        let ego = ActorSpec {
            direction: -1,
            bicycle_params: params(),
            ..actor(
                "ego",
                ActorRole::Ego,
                0,
                ValueOrRange::Value(50.0),
                ValueOrRange::Value(15.0),
            )
        };
        let npc = ActorSpec {
            direction: -1,
            lane_changes: vec![LaneChangeConfig {
                direction: LaneChangeDirection::Right,
                start_time: ValueOrRange::Value(2.5),
                duration: ValueOrRange::Value(3.0),
            }],
            bicycle_params: params(),
            ..actor(
                "npc",
                ActorRole::Npc,
                1,
                ValueOrRange::Value(70.0),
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
            ..spec(ScenarioType::CutInLeft, vec![ego, npc])
        }
    }

    /// `|py[H] - py[0]|`'s *signed* delta for `npc`, under `coord`, for the
    /// [`backward_lane_change_spec`] built with that coordinate system.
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
            let horizon = encoder.horizon();
            let py_start = extract_real(&model, encoder.get_d("npc", 0)).unwrap();
            let py_end = extract_real(&model, encoder.get_d("npc", horizon)).unwrap();
            delta = Some(py_end - py_start);
        });
        delta.unwrap()
    }

    /// `LaneChangeDirection::Right`/`Left` are relative to the
    /// actor's own heading, not an absolute lane-index step (see the doc
    /// comment on `LaneChangeDirection` and
    /// `CartesianEncoder::encode_smooth_lane_transition`, both of which map
    /// `Right => actor.direction`, `Left => -actor.direction`). A hardcoded
    /// `Right => 1, Left => -1` in
    /// `BicycleEncoder::encode_lane_coupling_with_lane_changes` would agree
    /// with cartesian only for a forward actor. `backward_lane_change_spec`
    /// puts `npc` at
    /// `direction: -1` performing a `Right` lane change on the *same* YAML
    /// under both coordinate systems; the two must move it the same way.
    #[test]
    fn test_backward_actor_lane_change_direction_matches_across_coordinate_systems() {
        let cartesian_delta =
            backward_lane_change_delta(crate::dsl::types::CoordinateSystem::Cartesian);
        // A backward actor's "Right" is the opposite road-frame direction,
        // so this must be a *decrease* in lane index (one `lane_width` of
        // -3.5 m), not an increase.
        assert!(
            (cartesian_delta - (-3.5)).abs() < 1e-6,
            "cartesian: backward actor's Right lane change should step lane index down \
             (delta -3.5), got {cartesian_delta}"
        );

        let bicycle_delta =
            backward_lane_change_delta(crate::dsl::types::CoordinateSystem::Bicycle);
        assert!(
            (bicycle_delta - cartesian_delta).abs() < 1e-6,
            "bicycle's lane-change delta ({bicycle_delta}) must agree with cartesian's \
             ({cartesian_delta}) for the same backward-actor Right lane change: both must \
             treat Right/Left as relative to the actor's own heading"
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
            let encoder = standard_encoder(cut_in_left_spec());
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
            let encoder = standard_encoder(cut_in_left_spec());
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
            let encoder = standard_encoder(cut_in_left_spec());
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
            let encoder = standard_encoder(cut_in_left_spec());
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
        use crate::ltl::formula::Proposition;

        let in_lane = |lane| {
            LTLFormula::Atom(Proposition::InLane {
                actor: "ego".to_string(),
                lane,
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
    /// when the actor sets it (D6, variant B). The npc starts in `[8, 10]` m/s. Without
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
