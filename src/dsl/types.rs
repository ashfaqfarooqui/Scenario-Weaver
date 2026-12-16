//! Core data structures for the scenario specification DSL.
//!
//! These types are deserialized from YAML input and drive the entire generation pipeline.
//!
//! A type that the docs mark as non-exhaustive can get a field or a variant in a minor
//! version. Outside this crate, you can read and change each field of a value that you have,
//! but a struct literal of the type does not compile. Get a [`ScenarioSpec`] from
//! [`parse_yaml`](crate::dsl::parser::parse_yaml) or
//! [`parse_yaml_file`](crate::dsl::parser::parse_yaml_file). Make a new value of a part with
//! its `new` function or with `Default`, and set the mode of one constraint with
//! [`ConstraintModes::with_mode`]. A `match` on a non-exhaustive enum needs a wildcard arm.
//!
//! # Example
//! ```
//! use scenario_weaver::dsl::parser::parse_yaml;
//! use scenario_weaver::dsl::types::{
//!     ActorRole, ActorSpec, Constraint, ConstraintMode, ConstraintModes, LaneChangeConfig,
//!     LaneChangeDirection, OptimizeMeasure, OptimizeSpec, RoadSpec, StraightRoadSpec,
//!     ValueOrRange,
//! };
//!
//! let mut spec = parse_yaml(
//!     "scenario_type: enter_lead
//! time_step: 0.5
//! duration: 8.0
//! road: { num_lanes: 2, lane_width: 3.5 }
//! actors:
//!   - { id: ego, role: ego, lane: 1, position: 0.0, initial_speed: 20.0, acceleration: [-3.0, 2.0] }
//!   - id: npc
//!     role: npc
//!     lane: 0
//!     position: 25.0
//!     initial_speed: 18.0
//!     acceleration: [-3.0, 2.0]
//!     lane_changes: [{ direction: left, start_time: 1.0, duration: 3.0 }]
//! min_ttc: 2.0
//! min_distance: 10.0
//! num_scenarios: 1
//! ",
//! )
//! .unwrap();
//! // Replace the road and the NPC with values that the code makes.
//! spec.road = Some(RoadSpec::Straight(StraightRoadSpec::new(3, 3.5)));
//! let mut npc = ActorSpec::new(
//!     "npc".to_string(),
//!     ActorRole::Npc,
//!     0,
//!     ValueOrRange::Range([20.0, 30.0]),
//!     ValueOrRange::Value(18.0),
//!     ValueOrRange::Range([-3.0, 2.0]),
//! );
//! npc.lane_changes
//!     .push(LaneChangeConfig::new(LaneChangeDirection::Left, 1.0, 3.0));
//! spec.actors[1] = npc;
//! spec.constraint_modes =
//!     ConstraintModes::default().with_mode(Constraint::MinTtc, ConstraintMode::Ignore);
//! spec.optimize = Some(OptimizeSpec::minimizing(
//!     OptimizeMeasure::Gap,
//!     ["ego".to_string(), "npc".to_string()],
//! ));
//! spec.validate().unwrap();
//! ```

use serde::de::{self, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use std::fmt;

// Pedestrian physics constants
//
// These are the true physical speeds, not a compensation for the
// encoding. They used to be divided by sqrt(2) (2.0 -> 1.41, 5.0 -> 3.54)
// because the encoder bounded velocity with a *box* — `|vx| <= v` and
// `|vy| <= v` — which contains the disk and so permits `sqrt(2)*v` on the
// diagonal. Shrinking the constant fixed the diagonal by breaking every other
// direction: a pedestrian crossing perpendicular to the road, which is the
// dominant case in this corpus, was capped at 1.41 m/s instead of 2.0. The
// compensation also changed the ratio of the minimum to the maximum.
//
// The bound is now an *octagon* (`encoders::pedestrian::encode_pedestrian_bounds_step`):
// `|vx| <= v`, `|vy| <= v` and `|vx| + |vy| <= sqrt(2)*v`. Still linear — eight
// half-planes, no case split, so the encoding stays in QF_LRA and the
// optimiser keeps working. It is exact on both axes and exact on the
// 45-degree diagonal (`|vx| = |vy| = v/sqrt(2)`, speed `v`), and its worst
// over-approximation of the disk is at the corner `(v, (sqrt(2)-1)v)`, whose
// speed is `1.0824*v` — 8.2 %, against the box's 41.4 %.

/// Maximum walking speed for pedestrians (m/s) - normal walk
pub const PEDESTRIAN_WALK_MAX_SPEED: f64 = 2.0;

/// Maximum running speed for pedestrians (m/s)
pub const PEDESTRIAN_RUN_MAX_SPEED: f64 = 5.0;

/// Maximum acceleration for pedestrians (m/s²)
pub const PEDESTRIAN_MAX_ACCELERATION: f64 = 1.0;

// Scenario envelope bounds
//
// `ScenarioSpec::validate` bounded `time_step` and `duration` from one side
// only, so `time_step: 1e-9` with `duration: 10.0` was accepted and then hung
// the process building 10^10 Z3 variables. These name the accepted range so
// the error message can quote it.

/// Smallest accepted `time_step` (s).
pub const MIN_TIME_STEP: f64 = 0.001;

/// Largest accepted `duration` (s).
pub const MAX_DURATION: f64 = 3600.0;

/// Largest accepted `duration / time_step`.
pub const MAX_TIME_STEPS: usize = 100_000;

/// Smallest accepted lane width (m).
pub const MIN_LANE_WIDTH: f64 = 1.0;

/// Largest accepted lane width (m).
pub const MAX_LANE_WIDTH: f64 = 20.0;

/// Whether a lane change scheduled to start at `start_step` has anywhere to
/// go within a `horizon`-step scenario.
///
/// `horizon` steps means the last valid index is `horizon`, but that index is
/// the *final* state — nothing simulates past it — so a change starting there
/// spans no time step at all and is discarded by the encoder. The comparison is `>=`, not
/// `>`. [`ScenarioSpec::validate`], `collect_lane_change_data` in `solver::encoder_utils` and
/// `CartesianEncoder::encode_smooth_lane_transition` all call this function, so they cannot
/// disagree.
#[must_use]
pub(crate) const fn lane_change_start_past_horizon(start_step: usize, horizon: usize) -> bool {
    start_step >= horizon
}

/// Fraction of the distance implied by an actor's declared initial speed that
/// a vehicle must actually cover over the scenario duration.
///
/// This is the forward-progress floor. It is a bound on *net displacement*
/// over the whole horizon, not a per-step speed floor, so a vehicle may still
/// brake hard — including to a full stop, which is exactly what a scenario
/// with a pedestrian in the road is for — but it cannot answer the whole
/// specification by parking. A per-step floor would forbid the emergency stop
/// outright; a "stopped for at most half the steps" cardinality constraint
/// would say precisely the right thing but needs one Boolean indicator per
/// step and turns propagation into search. One inequality per actor does not.
pub(crate) const MIN_FORWARD_PROGRESS_FRACTION: f64 = 0.5;

/// Fraction of an actor's declared initial speed that its longitudinal speed
/// must be back up to *at the final step of the horizon*.
///
/// The displacement floor above bounds only the average speed over the whole
/// horizon, and the cheapest way to satisfy an average is a monotone decay to
/// zero — `MIN_FORWARD_PROGRESS_FRACTION` alone lets an oncoming vehicle coast
/// to a dead stop by the end of the scenario and stay there, which every
/// distance/TTC check downstream is happy to call a near miss. A per-step
/// floor is still the wrong tool (see the constant above): it would forbid a
/// vehicle braking hard for a pedestrian in the road, which must stay legal.
///
/// A floor on the terminal speed only — not on any interior step — forbids
/// exactly the "ends stopped, or near it" case while leaving every interior
/// step free to dip to zero and recover: an emergency stop is a dip, not an
/// ending state. It is also still one linear inequality per actor
/// (`v[H] * dir` compared against `f * speed.min() * dir`, all compile-time
/// constants), so it stays in QF_LRA exactly like the displacement floor.
///
/// The "an emergency stop is a dip, not an ending state" argument above is
/// about a stop in the *middle* of the horizon, and it does not cover a stop
/// *at* the horizon, which a spec can require outright — an actor whose
/// declared `acceleration` band is strictly negative must shed speed at every
/// step, so it arrives at the last step at (or near) rest by construction.
/// Such a spec satisfies the displacement floor above but would fail this
/// floor alone if asserted unconditionally. `encode_forward_progress` therefore asserts this floor only
/// for actors whose declared speed and acceleration bands can still reach it
/// (`speed.max() + a_along_max * duration >= TERMINAL_SPEED_FRACTION *
/// speed.min()`); an actor that could hold its speed and merely prefers not to
/// — the coasting oncoming vehicle this constant exists for — is unaffected.
pub(crate) const TERMINAL_SPEED_FRACTION: f64 = 0.5;

/// Default of `rules.lateral_velocity_ratio`. It corresponds to a maximum heading of about 8.5°.
pub(crate) const DEFAULT_LATERAL_VELOCITY_RATIO: f64 = 0.15;

/// Default of `rules.max_lateral_speed` (m/s).
pub(crate) const DEFAULT_MAX_LATERAL_SPEED: f64 = 2.0;

/// Default of `rules.road_length_per_second` (m/s). It is about 108 km/h.
pub(crate) const DEFAULT_ROAD_LENGTH_PER_SECOND: f64 = 30.0;

/// Default levels of the TTC ladder of the `MinimizeTtc` and `MaximizeTtc` objectives (s).
///
/// The steps are fine where TTC matters (0.25 s below 1 s) and coarse where it does not
/// (10 s beyond 30 s). See `rules.ttc_levels`.
pub(crate) const DEFAULT_TTC_LEVELS: [f64; 21] = [
    0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0, 10.0, 12.5, 15.0, 20.0,
    25.0, 30.0, 40.0, 60.0,
];

/// Default of `rules.curve_lateral_acceleration` (m/s²).
///
/// UN Regulation No. 79 (steering equipment), paragraph 5.6.2.1.3 (b), limits the specified
/// maximum lateral acceleration `aysmax` of a lane-keeping function (ACSF of Category B1) of a
/// car (M1, N1) to 3 m/s² at all speeds (E/ECE/324/Rev.1/Add.78/Rev.2/Amend.3). Thus an
/// automated car does not turn harder than this in normal operation.
pub(crate) const DEFAULT_CURVE_LATERAL_ACCELERATION: f64 = 3.0;

/// Default width of a reference-speed bucket of the bicycle model (m/s).
pub(crate) const DEFAULT_BICYCLE_SPEED_BUCKET_WIDTH: f64 = 5.0;

/// Default upper bound on the number of speed buckets of one actor in the bicycle model.
pub(crate) const DEFAULT_BICYCLE_MAX_SPEED_BUCKETS: usize = 8;

/// Default longitudinal divisor of the pedestrian safety box.
///
/// A divisor, not a ratio. `x / 2.0` and `x * 0.5` are equal in IEEE-754, but `x / 1.5`
/// and `x * (1.0 / 1.5)` are not. The division form keeps the arithmetic of the encoder
/// and the validator equal to the arithmetic before the `rules:` block.
pub(crate) const DEFAULT_PEDESTRIAN_BOX_LONGITUDINAL_DIVISOR: f64 = 2.0;

/// Default lateral divisor of the pedestrian safety box. See the longitudinal divisor.
pub(crate) const DEFAULT_PEDESTRIAN_BOX_LATERAL_DIVISOR: f64 = 1.5;

/// The message for an actor that still sets the removed key `behavior.speed_retention`.
/// It replaces the unknown-key message of serde for this one key.
const REMOVED_SPEED_RETENTION: &str =
    "behavior.speed_retention was removed; use the actor key speed_limits: [min, max]";

/// Constraint enforcement mode
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[derive(Default)]
pub enum ConstraintMode {
    /// Enforce constraint: G(constraint) - must hold at all times
    #[default]
    Enforce,
    /// Violate constraint: F(NOT constraint) - must be violated at some point
    Violate,
    /// Ignore constraint: not added to the formula
    Ignore,
}

/// Optimization target for finding worst-case or best-case scenarios.
///
/// Each variant except `MinimizePet` is scored over the same "same lane" predicate and
/// closing-speed floor that `compute_validation_metrics` uses when it reports
/// `min_distance` and `min_ttc`, so the quantity optimised is the quantity reported. `docs/optimizer.md` documents the
/// encoding; the objective region of `src/solver/encoder.rs` implements it.
///
/// YAML spells these in `snake_case` (`minimize_ttc`); the CLI's `--optimize` spells the
/// same set in `kebab-case` (`min-ttc`). The two are not interchangeable.
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum OptimizationTarget {
    /// No optimization - find any satisfying solution (default, backward compatible)
    #[default]
    None,
    /// Minimize the smallest same-lane time-to-collision — the worst near-miss the
    /// constraints allow.
    ///
    /// The reported optimum is a certified **upper** bound on the min-TTC of the
    /// trajectory shipped with it.
    MinimizeTtc,
    /// Minimize the smallest same-lane longitudinal gap — the closest approach.
    MinimizeDistance,
    /// **Maximize** the highest same-lane closing speed — the most severe interaction.
    ///
    /// Severity correlates with relative impact speed, and the encoder drives that *up*.
    /// There is no weighted combination of TTC and distance anywhere, and never was —
    /// which is why the variant is named `MaximizeSeverity`, not `MinimizeSeverity`: the
    /// latter name would describe an encoding that does not exist. Use `MaximizeTtc` if what you want is the
    /// *safest* scenario; this one asks for the worst.
    MaximizeSeverity,
    /// Maximize the smallest same-lane time-to-collision — the safest scenario.
    ///
    /// This maximises **TTC**, not gap: the largest TTC is reached by matching speeds
    /// rather than by separating, so the returned scenario may have a small gap. The
    /// reported optimum is a certified **lower** bound on the min-TTC of the trajectory,
    /// and saturates at the top of `rules.ttc_levels` (60 s by default).
    MaximizeTtc,
    /// Minimize the post-encroachment time (PET) of a pair whose paths cross — the
    /// smallest time margin at the conflict zone.
    ///
    /// Only `optimize: { minimize: pet, actors: [a, b] }` selects it. The key
    /// `optimization_target` does not accept it.
    #[serde(skip_deserializing)]
    MinimizePet,
}

impl OptimizationTarget {
    /// The name of the target in the YAML key `optimization_target` (`snake_case`). The JSON
    /// field `optimization.target` holds this name.
    pub(crate) fn yaml_name(self) -> &'static str {
        match self {
            OptimizationTarget::None => "none",
            OptimizationTarget::MinimizeTtc => "minimize_ttc",
            OptimizationTarget::MinimizeDistance => "minimize_distance",
            OptimizationTarget::MaximizeSeverity => "maximize_severity",
            OptimizationTarget::MaximizeTtc => "maximize_ttc",
            OptimizationTarget::MinimizePet => "minimize_pet",
        }
    }
}

/// A measure that the `optimize:` key of a spec can name.
///
/// Each measure has an optimizer form in `src/solver/measures.rs`. YAML spells these in
/// `snake_case` (`relative_speed`).
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum OptimizeMeasure {
    /// The same-lane longitudinal gap of the pair (m).
    Gap,
    /// The same-lane time-to-collision of the pair (s), over the TTC ladder.
    Ttc,
    /// The same-lane closing speed of the pair (m/s): the speed at which the two actors approach
    /// each other. The objective maximizes it.
    RelativeSpeed,
    /// The post-encroachment time of a pair whose paths cross (s), in whole steps of
    /// `time_step`.
    Pet,
}

impl OptimizeMeasure {
    /// The YAML name of the measure.
    pub fn name(self) -> &'static str {
        match self {
            OptimizeMeasure::Gap => "gap",
            OptimizeMeasure::Ttc => "ttc",
            OptimizeMeasure::RelativeSpeed => "relative_speed",
            OptimizeMeasure::Pet => "pet",
        }
    }

    /// True if the measure needs a pair with conflict zones, whose paths cross or merge
    /// (`pet`), false if it needs a pair with a shared frame (`gap`, `ttc`,
    /// `relative_speed`).
    fn needs_crossing(self) -> bool {
        self == OptimizeMeasure::Pet
    }
}

/// The `optimize:` key of a spec: a measure, a direction and a pair of actors.
///
/// The YAML is `optimize: { minimize: <measure>, actors: [<id>, <id>] }`, or `maximize:`
/// in place of `minimize:`. The objective reads only the named pair.
/// [`ScenarioSpec::validate`] rejects a spec that gives both directions or neither, a
/// direction that the measure does not support, an actor that the spec does not have, and
/// a spec that also sets `optimization_target`.
#[derive(Debug, Clone, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct OptimizeSpec {
    /// The measure to minimize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub minimize: Option<OptimizeMeasure>,
    /// The measure to maximize.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub maximize: Option<OptimizeMeasure>,
    /// The ids of the two actors of the pair.
    pub actors: Vec<String>,
}

impl OptimizeSpec {
    /// An optimizer target that minimizes `measure` for the pair `actors`.
    pub fn minimizing(measure: OptimizeMeasure, actors: [String; 2]) -> Self {
        Self {
            minimize: Some(measure),
            maximize: None,
            actors: actors.into(),
        }
    }

    /// An optimizer target that maximizes `measure` for the pair `actors`.
    pub fn maximizing(measure: OptimizeMeasure, actors: [String; 2]) -> Self {
        Self {
            minimize: None,
            maximize: Some(measure),
            actors: actors.into(),
        }
    }

    /// The [`OptimizationTarget`] with the same measure and direction, or `None` if the
    /// direction is missing, given twice, or not supported for the measure.
    ///
    /// The supported pairs are minimize `gap`, minimize `ttc`, maximize `ttc`, maximize
    /// `relative_speed` and minimize `pet`.
    pub fn target(&self) -> Option<OptimizationTarget> {
        match (self.minimize, self.maximize) {
            (Some(OptimizeMeasure::Gap), None) => Some(OptimizationTarget::MinimizeDistance),
            (Some(OptimizeMeasure::Ttc), None) => Some(OptimizationTarget::MinimizeTtc),
            (None, Some(OptimizeMeasure::Ttc)) => Some(OptimizationTarget::MaximizeTtc),
            (None, Some(OptimizeMeasure::RelativeSpeed)) => {
                Some(OptimizationTarget::MaximizeSeverity)
            }
            (Some(OptimizeMeasure::Pet), None) => Some(OptimizationTarget::MinimizePet),
            _ => None,
        }
    }

    /// Check the direction and the actors against `actors`.
    fn validate(&self, actors: &[ActorSpec]) -> Result<(), String> {
        let (direction, measure) = match (self.minimize, self.maximize) {
            (Some(measure), None) => ("minimize", measure),
            (None, Some(measure)) => ("maximize", measure),
            _ => {
                return Err("optimize must have exactly one of minimize: and maximize:".to_string())
            }
        };
        if self.target().is_none() {
            return Err(format!(
                "optimize cannot {direction} {}; the supported targets are minimize \
                 gap, minimize ttc, maximize ttc, maximize relative_speed and minimize pet",
                measure.name()
            ));
        }
        if self.actors.len() != 2 || self.actors[0] == self.actors[1] {
            return Err(format!(
                "optimize.actors must name two different actors, got {:?}",
                self.actors
            ));
        }
        for id in &self.actors {
            if !actors.iter().any(|actor| &actor.id == id) {
                return Err(format!(
                    "optimize.actors names `{id}`, which is not an actor of the spec"
                ));
            }
        }
        Ok(())
    }
}

/// Coordinate system for scenario generation
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum CoordinateSystem {
    /// Cartesian coordinates (x, y) with discrete lane assignments (default, for backward compatibility)
    #[default]
    Cartesian,
    /// Bicycle model (x, y, θ, v) with heading tracking and steering constraints
    Bicycle,
}

/// The side of a lane change: the left or the right of the direction of travel of the actor.
///
/// The side is physical and agrees with OpenDRIVE. In OpenDRIVE the `t` axis is positive to the
/// left of the reference line (ASAM OpenDRIVE, §8.3), and the lanes on the left have positive
/// ids (§11.3). In the frame of the path of an actor, `d` is positive to the left. Thus left is
/// `+d` on each path:
///
/// - On the path `road_fwd` (travel in `+x`), left is `+y`.
/// - On the path `road_bwd` (travel in `-x`), left is `-y`.
///
/// The lane index does not follow the side. Lane 0 is always the lane with the lowest `y`, at
/// `y = lane * lane_width + lane_width / 2`. Thus on `road_fwd` a `Left` lane change goes to
/// the next higher lane index, and on `road_bwd` to the next lower lane index
/// (`LateralFrame::lane_change_delta`).
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum LaneChangeDirection {
    /// Move to the lane on the left of the actor (`+d` on its path). On `road_fwd` this is the
    /// lane with the next higher index (higher `y`).
    Left,
    /// Move to the lane on the right of the actor (`-d` on its path). On `road_fwd` this is the
    /// lane with the next lower index (lower `y`).
    Right,
}

/// Lane change configuration
///
/// The solver discovers lane change trajectories dynamically using smoothness
/// constraints, rather than pre-computing them with polynomials.
///
/// Note: Multiple lane changes can be specified as a `Vec<LaneChangeConfig>`.
/// Presence in the vec implies enabled (no explicit enabled field needed).
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct LaneChangeConfig {
    /// Direction of the lane change, relative to the heading of the actor.
    pub direction: LaneChangeDirection,
    /// Start time (s). One value: a range is not allowed.
    pub start_time: f64,
    /// Duration (s). One value: a range is not allowed.
    pub duration: f64,
}

impl LaneChangeConfig {
    /// A lane change to the side `direction` that starts at `start_time` (s) and takes
    /// `duration` (s).
    pub fn new(direction: LaneChangeDirection, start_time: f64, duration: f64) -> Self {
        Self {
            direction,
            start_time,
            duration,
        }
    }
}

/// The size of the bounding box of an actor (m).
///
/// The OpenSCENARIO export writes it as the `BoundingBox` of the entity. The solver does not
/// read it: `min_distance` stays a distance from centre to centre.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ActorDimensions {
    /// Length along the heading of the actor (m).
    pub length: f64,
    /// Width across the heading of the actor (m).
    pub width: f64,
    /// Height (m).
    pub height: f64,
}

impl ActorDimensions {
    /// Default size of a vehicle: 4.5 x 1.8 x 1.4 m, the preset of `openscenario-rs`.
    pub const VEHICLE: Self = Self {
        length: 4.5,
        width: 1.8,
        height: 1.4,
    };
    /// Default size of a pedestrian: 0.6 x 0.6 x 1.8 m, the preset of `openscenario-rs`.
    pub const PEDESTRIAN: Self = Self {
        length: 0.6,
        width: 0.6,
        height: 1.8,
    };

    /// The default size for `role`.
    pub fn default_for(role: ActorRole) -> Self {
        match role {
            ActorRole::Pedestrian => Self::PEDESTRIAN,
            ActorRole::Ego | ActorRole::Npc => Self::VEHICLE,
        }
    }
}

impl Default for ActorDimensions {
    fn default() -> Self {
        Self::VEHICLE
    }
}

/// Kinematic bicycle model parameters for a single actor.
///
/// Models vehicle dynamics with front-wheel steering. The minimum turn radius
/// is the exact kinematic one, `wheelbase / tan(max_steering_angle)` — see
/// [`BicycleParams::min_turn_radius`].
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BicycleParams {
    /// Wheelbase in meters (distance between front and rear axles)
    pub wheelbase: f64,
    /// Maximum steering angle in radians (at front wheels)
    pub max_steering_angle: f64,
    /// Maximum steering rate in radians per second
    pub max_steering_rate: f64,
}

impl BicycleParams {
    /// Validate bicycle parameters
    pub fn validate(&self) -> Result<(), String> {
        if self.wheelbase <= 0.0 {
            return Err("wheelbase must be positive".to_string());
        }
        if self.max_steering_angle <= 0.0 {
            return Err("max_steering_angle must be positive".to_string());
        }
        // `min_turn_radius` divides by `tan(max_steering_angle)`, which is
        // singular at pi/2 and negative beyond it. A steering angle at or past
        // 90 deg is not a vehicle in any case.
        if self.max_steering_angle >= std::f64::consts::FRAC_PI_2 {
            return Err(format!(
                "max_steering_angle must be below pi/2 ({:.4} rad), got {}",
                std::f64::consts::FRAC_PI_2,
                self.max_steering_angle
            ));
        }
        if self.max_steering_rate <= 0.0 {
            return Err("max_steering_rate must be positive".to_string());
        }
        Ok(())
    }

    /// Minimum turn radius of the kinematic bicycle model, `R = L / tan(δ_max)`.
    ///
    /// This is the exact geometric relation, not the small-angle
    /// `L / δ_max` this used to return. The two differ by
    /// `tan(δ_max) / δ_max`, which at the 0.6 rad default steering lock of
    /// `examples/bicycle_lane_change.yaml` is 14 %: 2.7 / tan(0.6) = 3.95 m,
    /// against the 4.5 m the old formula (and `docs/coordinate-systems.md`)
    /// advertised.
    ///
    /// `BicycleParams::validate` keeps `max_steering_angle` in (0, pi/2), so
    /// the tangent is finite and positive here.
    #[must_use]
    pub fn min_turn_radius(&self) -> f64 {
        self.wheelbase / self.max_steering_angle.tan()
    }
}

/// Scenario-level defaults for bicycle model parameters.
///
/// Applied to any actor that does not specify its own [`BicycleParams`].
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BicycleConfig {
    /// Default wheelbase for actors without specific bicycle_params
    pub default_wheelbase: f64,
    /// Default max steering angle for actors without specific bicycle_params
    pub default_max_steering_angle: f64,
    /// Default max steering rate for actors without specific bicycle_params
    pub default_max_steering_rate: f64,
}

impl BicycleConfig {
    /// Validate bicycle configuration
    pub fn validate(&self) -> Result<(), String> {
        if self.default_wheelbase <= 0.0 {
            return Err("default_wheelbase must be positive".to_string());
        }
        if self.default_max_steering_angle <= 0.0 {
            return Err("default_max_steering_angle must be positive".to_string());
        }
        if self.default_max_steering_angle >= std::f64::consts::FRAC_PI_2 {
            return Err(format!(
                "default_max_steering_angle must be below pi/2 ({:.4} rad), got {}",
                std::f64::consts::FRAC_PI_2,
                self.default_max_steering_angle
            ));
        }
        if self.default_max_steering_rate <= 0.0 {
            return Err("default_max_steering_rate must be positive".to_string());
        }
        Ok(())
    }

    /// Convert to BicycleParams
    pub fn to_params(&self) -> BicycleParams {
        BicycleParams {
            wheelbase: self.default_wheelbase,
            max_steering_angle: self.default_max_steering_angle,
            max_steering_rate: self.default_max_steering_rate,
        }
    }
}

/// Which of the eight per-constraint modes is being asked for.
///
/// `ConstraintModes` used to expose seven public accessors
/// (`min_ttc()`, `min_distance()`, ...) that were the same 4-line match
/// copy-pasted seven times, once per field. This enum plus
/// [`ConstraintModes::mode_for`] is the single real implementation; the seven
/// named methods below are kept as one-line wrappers only because they are
/// public API called from `src/scenarios/pedestrian_crossing.rs`
/// and elsewhere — removing them would be a breaking rename.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Constraint {
    /// The `min_ttc` constraint.
    MinTtc,
    /// The `min_distance` constraint.
    MinDistance,
    /// The `max_velocity` constraint.
    MaxVelocity,
    /// The `min_velocity` constraint.
    MinVelocity,
    /// The `min_lateral_distance` constraint.
    MinLateralDistance,
    /// The `max_relative_velocity` constraint.
    MaxRelativeVelocity,
    /// The `zone_order` constraint (`crossing_conflict`: zone exclusion and order).
    ZoneOrder,
    /// The `pet` constraint (`crossing_conflict`: the PET minimum).
    Pet,
}

/// Per-constraint enforcement configuration.
///
/// Controls how each safety constraint is treated during generation:
/// enforced (must hold), violated (adversarial), or ignored.
///
/// `Deserialize` is hand-written rather than derived (see
/// `impl<'de> Deserialize<'de> for ConstraintModes` below) for two reasons
/// that `#[serde(untagged)]` cannot give us:
///   1. The `Detailed { .. }` mapping form needs `#[serde(deny_unknown_fields)]`
///      so `{min_tcc: violate}` (typo of `min_ttc`) is a parse error naming
///      the bad key, not a silently-ignored field that leaves the constraint
///      at its default. Serde does not support `#[serde(deny_unknown_fields)]`
///      on one variant of an enum (confirmed: `unknown serde variant
///      attribute`), so the mapping form is deserialized through a private
///      `DetailedConstraintModesRaw` struct that does carry the attribute.
///   2. The shorthand string form needs a custom error naming the valid
///      values when it does not match one of them, e.g. `violate-all` (a
///      hyphen typo of `violate_all`) used to deserialize successfully as an
///      arbitrary `String` and then silently fall through the accessors'
///      `_ => ConstraintMode::Enforce` arm — the exact inverse of the
///      adversarial intent the user wrote, with no error and no warning.
#[derive(Debug, Clone, Serialize)]
#[serde(untagged)]
pub enum ConstraintModes {
    /// Individual mode per constraint (e.g., enforce TTC but violate distance).
    ///
    /// In YAML, a key that the mapping does not give gets `enforce`.
    ///
    /// A later version can add a field. Outside this crate, start from
    /// [`ConstraintModes::default()`] and set a mode with [`ConstraintModes::with_mode`].
    #[non_exhaustive]
    Detailed {
        /// Mode of the `min_ttc` constraint.
        min_ttc: ConstraintMode,
        /// Mode of the `min_distance` constraint.
        min_distance: ConstraintMode,
        /// Mode of the `max_velocity` constraint.
        max_velocity: ConstraintMode,
        /// Mode of the `min_velocity` constraint.
        min_velocity: ConstraintMode,
        /// Mode of the `min_lateral_distance` constraint.
        min_lateral_distance: ConstraintMode,
        /// Mode of the `max_relative_velocity` constraint.
        max_relative_velocity: ConstraintMode,
        /// Mode of the `zone_order` constraint: zone exclusion and order of
        /// `crossing_conflict`, which takes no `min_distance`.
        zone_order: ConstraintMode,
        /// Mode of the `pet` constraint: the PET minimum of `crossing_conflict`, which
        /// takes no `min_ttc`.
        pet: ConstraintMode,
    },
    /// Bulk mode string: `"violate_all"`, `"ignore_all"`, or `"enforce_all"`.
    Shorthand(ConstraintShorthand),
}

/// The three bulk values `constraint_modes` accepts as a single string.
///
/// The payload of `ConstraintModes::Shorthand` used to be a bare
/// `String`. The custom `Deserialize` already turns a typo'd shorthand
/// into a parse error naming the valid values, but the type still allowed
/// constructing an invalid one directly (`ConstraintModes::Shorthand("bogus".into())`
/// compiled fine); `mode_for`'s `Shorthand` arm below could only guard
/// against that with a runtime `unreachable!()`. A three-variant enum makes
/// the invalid state unrepresentable instead.
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub enum ConstraintShorthand {
    /// `violate_all`: each constraint gets [`ConstraintMode::Violate`].
    #[serde(rename = "violate_all")]
    ViolateAll,
    /// `ignore_all`: each constraint gets [`ConstraintMode::Ignore`].
    #[serde(rename = "ignore_all")]
    IgnoreAll,
    /// `enforce_all`: each constraint gets [`ConstraintMode::Enforce`].
    #[serde(rename = "enforce_all")]
    EnforceAll,
}

/// Deserialization target for the `Detailed` mapping form only. Exists
/// purely so `#[serde(deny_unknown_fields)]` can be attached to it (serde
/// rejects that attribute on an individual enum variant), then its fields are
/// moved into the real `ConstraintModes::Detailed { .. }` — see the impl
/// below.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct DetailedConstraintModesRaw {
    #[serde(default)]
    min_ttc: ConstraintMode,
    #[serde(default)]
    min_distance: ConstraintMode,
    /// Read only to reject it with a message that tells why: see `visit_map`.
    #[serde(default)]
    max_acceleration: Option<de::IgnoredAny>,
    #[serde(default)]
    max_velocity: ConstraintMode,
    #[serde(default)]
    min_velocity: ConstraintMode,
    #[serde(default)]
    min_lateral_distance: ConstraintMode,
    #[serde(default)]
    max_relative_velocity: ConstraintMode,
    #[serde(default)]
    zone_order: ConstraintMode,
    #[serde(default)]
    pet: ConstraintMode,
}

impl<'de> Deserialize<'de> for ConstraintModes {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        struct ConstraintModesVisitor;

        impl<'de> Visitor<'de> for ConstraintModesVisitor {
            type Value = ConstraintModes;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(
                    f,
                    "a mapping of individual constraint modes (min_ttc, min_distance, \
                     max_velocity, min_velocity, min_lateral_distance, \
                     max_relative_velocity, zone_order, pet), or one of the strings \"violate_all\", \
                     \"ignore_all\", \"enforce_all\""
                )
            }

            fn visit_str<E>(self, v: &str) -> Result<Self::Value, E>
            where
                E: de::Error,
            {
                match v {
                    "violate_all" => {
                        Ok(ConstraintModes::Shorthand(ConstraintShorthand::ViolateAll))
                    }
                    "ignore_all" => Ok(ConstraintModes::Shorthand(ConstraintShorthand::IgnoreAll)),
                    "enforce_all" => {
                        Ok(ConstraintModes::Shorthand(ConstraintShorthand::EnforceAll))
                    }
                    other => Err(E::custom(format!(
                        "unknown constraint_modes value '{other}'. Valid values: \
                         violate_all, ignore_all, enforce_all (or a mapping of \
                         per-constraint modes)"
                    ))),
                }
            }

            fn visit_map<A>(self, map: A) -> Result<Self::Value, A::Error>
            where
                A: MapAccess<'de>,
            {
                let raw = DetailedConstraintModesRaw::deserialize(
                    de::value::MapAccessDeserializer::new(map),
                )?;
                // Report-only key: no scenario type lowers a mode on
                // this field, so `max_acceleration: enforce` used to give a
                // model that broke the bound. Reject the key instead.
                if raw.max_acceleration.is_some() {
                    return Err(de::Error::custom(
                        "max_acceleration takes no constraint mode: the top-level \
                         max_acceleration and max_deceleration are report-only, and the \
                         solver does not bound acceleration with them. Remove the key \
                         from constraint_modes; to bound an actor's acceleration, set \
                         its own `acceleration` range",
                    ));
                }
                Ok(ConstraintModes::Detailed {
                    min_ttc: raw.min_ttc,
                    min_distance: raw.min_distance,
                    max_velocity: raw.max_velocity,
                    min_velocity: raw.min_velocity,
                    min_lateral_distance: raw.min_lateral_distance,
                    max_relative_velocity: raw.max_relative_velocity,
                    zone_order: raw.zone_order,
                    pet: raw.pet,
                })
            }
        }

        deserializer.deserialize_any(ConstraintModesVisitor)
    }
}

impl Default for ConstraintModes {
    fn default() -> Self {
        // This used to disagree with the per-field `#[serde(default)]`
        // (which resolves to `ConstraintMode::default()` = `Enforce` for every
        // field), so omitting `constraint_modes` entirely and writing a
        // *partial* `Detailed` block gave different semantics for
        // `min_velocity`, `min_lateral_distance` and `max_relative_velocity`
        // — the first left them `Ignore`, the second silently flipped them to
        // `Enforce`. Reconciled here in favour of `Enforce`: these three are
        // still `Option<f64>` scalars on `ScenarioSpec` that default to
        // `None`, so an omitted `constraint_modes` block was already inert
        // for them in every shipped example and test fixture (verified: grep
        // finds no example that sets `min_velocity`/`min_lateral_distance`/
        // `max_relative_velocity` without also spelling out `constraint_modes`
        // explicitly). `Enforce` is also the safer default in general: a user
        // who sets one of these numeric bounds and does not touch
        // `constraint_modes` at all almost certainly means for it to hold,
        // not to be silently inert — the same "wrong silently" failure mode
        // this issue exists to remove from the shorthand string.
        ConstraintModes::Detailed {
            min_ttc: ConstraintMode::Enforce,
            min_distance: ConstraintMode::Enforce,
            max_velocity: ConstraintMode::Enforce,
            min_velocity: ConstraintMode::Enforce,
            min_lateral_distance: ConstraintMode::Enforce,
            max_relative_velocity: ConstraintMode::Enforce,
            zone_order: ConstraintMode::Enforce,
            pet: ConstraintMode::Enforce,
        }
    }
}

impl ConstraintModes {
    /// The one real implementation behind the six named accessors below.
    pub fn mode_for(&self, constraint: Constraint) -> ConstraintMode {
        match self {
            ConstraintModes::Detailed {
                min_ttc,
                min_distance,
                max_velocity,
                min_velocity,
                min_lateral_distance,
                max_relative_velocity,
                zone_order,
                pet,
            } => match constraint {
                Constraint::MinTtc => *min_ttc,
                Constraint::MinDistance => *min_distance,
                Constraint::MaxVelocity => *max_velocity,
                Constraint::MinVelocity => *min_velocity,
                Constraint::MinLateralDistance => *min_lateral_distance,
                Constraint::MaxRelativeVelocity => *max_relative_velocity,
                Constraint::ZoneOrder => *zone_order,
                Constraint::Pet => *pet,
            },
            // This used to be duplicated seven times, once per
            // accessor, with a `_ => ConstraintMode::Enforce` fallback that
            // made a typo'd shorthand silently enforce rather than error.
            // `ConstraintShorthand` has exactly these
            // three variants, so this match is exhaustive with no `_` arm and
            // no runtime fallback — a future shorthand value nobody taught
            // this function about is a compile error, not a silent `Enforce`.
            ConstraintModes::Shorthand(shorthand) => match shorthand {
                ConstraintShorthand::ViolateAll => ConstraintMode::Violate,
                ConstraintShorthand::IgnoreAll => ConstraintMode::Ignore,
                ConstraintShorthand::EnforceAll => ConstraintMode::Enforce,
            },
        }
    }

    /// Get the mode for min_ttc constraint
    pub fn min_ttc(&self) -> ConstraintMode {
        self.mode_for(Constraint::MinTtc)
    }

    /// Get the mode for min_distance constraint
    pub fn min_distance(&self) -> ConstraintMode {
        self.mode_for(Constraint::MinDistance)
    }

    /// Get the mode for max_velocity constraint
    pub fn max_velocity(&self) -> ConstraintMode {
        self.mode_for(Constraint::MaxVelocity)
    }

    /// Get the mode for min_velocity constraint
    pub fn min_velocity(&self) -> ConstraintMode {
        self.mode_for(Constraint::MinVelocity)
    }

    /// Get the mode for min_lateral_distance constraint
    pub fn min_lateral_distance(&self) -> ConstraintMode {
        self.mode_for(Constraint::MinLateralDistance)
    }

    /// Get the mode for max_relative_velocity constraint
    pub fn max_relative_velocity(&self) -> ConstraintMode {
        self.mode_for(Constraint::MaxRelativeVelocity)
    }

    /// Get the mode for zone_order constraint
    pub fn zone_order(&self) -> ConstraintMode {
        self.mode_for(Constraint::ZoneOrder)
    }

    /// Get the mode for pet constraint
    pub fn pet(&self) -> ConstraintMode {
        self.mode_for(Constraint::Pet)
    }

    /// These modes, with `mode` for `constraint`. The result has the mapping form
    /// ([`ConstraintModes::Detailed`]). Each other constraint keeps its mode, also when `self`
    /// has the shorthand form.
    #[must_use]
    pub fn with_mode(self, constraint: Constraint, mode: ConstraintMode) -> Self {
        let mode_of = |c: Constraint| {
            if c == constraint {
                mode
            } else {
                self.mode_for(c)
            }
        };
        ConstraintModes::Detailed {
            min_ttc: mode_of(Constraint::MinTtc),
            min_distance: mode_of(Constraint::MinDistance),
            max_velocity: mode_of(Constraint::MaxVelocity),
            min_velocity: mode_of(Constraint::MinVelocity),
            min_lateral_distance: mode_of(Constraint::MinLateralDistance),
            max_relative_velocity: mode_of(Constraint::MaxRelativeVelocity),
            zone_order: mode_of(Constraint::ZoneOrder),
            pet: mode_of(Constraint::Pet),
        }
    }
}

/// Role of an actor in the scenario.
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[non_exhaustive]
pub enum ActorRole {
    /// The autonomous vehicle under test.
    #[serde(rename = "ego")]
    Ego,
    /// A non-player-character vehicle (other traffic).
    #[serde(rename = "npc")]
    Npc,
    /// A pedestrian with simplified physics (no steering model).
    #[serde(rename = "pedestrian")]
    Pedestrian,
}

impl std::fmt::Display for ActorRole {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ActorRole::Ego => write!(f, "ego"),
            ActorRole::Npc => write!(f, "npc"),
            ActorRole::Pedestrian => write!(f, "pedestrian"),
        }
    }
}

/// The type of driving scenario to generate.
///
/// Each variant has its own scenario model in the crate. The model gives the behavioral
/// LTL and the validation rules of that scenario type.
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum ScenarioType {
    /// An NPC enters the lane of the ego, ahead of the ego. The direction of its lane
    /// changes gives the side. The two actors drive on one path.
    EnterLead,
    /// The lead vehicle in the lane of the ego, ahead of the ego, leaves that lane. The
    /// direction of its lane changes gives the side. The ego does not change lane. The two
    /// actors drive on one path.
    ExitLead,
    /// One actor (the passer) passes another actor (the passed) on one path. The passer leaves
    /// the lane, then comes back ahead of the passed actor. `behavior.passer` and
    /// `behavior.passed` name the two roles. The other actors are traffic.
    Pass,
    /// The ego follows or approaches an object ahead in its lane, and no actor changes lane.
    /// The object drives on the path of the ego. An object on the opposite path is an error: use `pass`
    /// with `behavior.oncoming`. The speed ranges
    /// and the modes of `min_ttc` and `min_distance` give follow, approach or a static object.
    Longitudinal,
    /// Pedestrian crosses the road while ego approaches.
    PedestrianCrossing,
    /// The paths of two actors cross (relation `Crossing`). `behavior.first` passes its
    /// conflict zone first, and `behavior.second` enters its zone a PET later. The `path:` key
    /// of each actor gives its path.
    CrossingConflict,
    /// The paths of two actors merge (relation `Merge`). `behavior.first` passes the merge
    /// point first, and `behavior.second` enters the overlap before the point a PET later.
    /// After the point, the two actors keep `min_distance`, and `min_ttc` if the YAML gives
    /// it. The `path:` key of each actor gives its path.
    MergeConflict,
}

impl std::fmt::Display for ScenarioType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ScenarioType::EnterLead => write!(f, "enter_lead"),
            ScenarioType::ExitLead => write!(f, "exit_lead"),
            ScenarioType::Pass => write!(f, "pass"),
            ScenarioType::Longitudinal => write!(f, "longitudinal"),
            ScenarioType::PedestrianCrossing => write!(f, "pedestrian_crossing"),
            ScenarioType::CrossingConflict => write!(f, "crossing_conflict"),
            ScenarioType::MergeConflict => write!(f, "merge_conflict"),
        }
    }
}

impl ScenarioType {
    /// Get the scenario model for this scenario type
    pub(crate) fn get_model(self) -> Box<dyn crate::scenarios::ScenarioModel> {
        match self {
            ScenarioType::EnterLead => Box::new(crate::scenarios::enter_lead::EnterLeadModel),
            ScenarioType::ExitLead => Box::new(crate::scenarios::exit_lead::ExitLeadModel),
            ScenarioType::Pass => Box::new(crate::scenarios::pass::PassModel),
            ScenarioType::Longitudinal => {
                Box::new(crate::scenarios::longitudinal::LongitudinalModel)
            }
            ScenarioType::PedestrianCrossing => {
                Box::new(crate::scenarios::pedestrian_crossing::PedestrianCrossingModel)
            }
            ScenarioType::CrossingConflict => {
                Box::new(crate::scenarios::crossing_conflict::CrossingConflictModel)
            }
            ScenarioType::MergeConflict => {
                Box::new(crate::scenarios::merge_conflict::MergeConflictModel)
            }
        }
    }

    /// True if the scenario type reads conflict zones, `pet` and the roles `behavior.first`
    /// and `behavior.second`: `crossing_conflict` and `merge_conflict`.
    fn has_conflict_zones(self) -> bool {
        matches!(
            self,
            ScenarioType::CrossingConflict | ScenarioType::MergeConflict
        )
    }
}

/// The road of a scenario: a straight road or a T-junction preset.
///
/// The YAML gives one of two forms. The straight form has the keys of
/// [`StraightRoadSpec`]. The junction form has one key, `t_junction`, with the values of
/// [`TJunctionSpec`]. The serialized form is the YAML form.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(try_from = "RoadSpecInput", into = "RoadSpecInput")]
#[non_exhaustive]
pub enum RoadSpec {
    /// One straight road with lanes side by side.
    Straight(StraightRoadSpec),
    /// A T-junction with one lane in each direction on each arm.
    TJunction(TJunctionSpec),
}

impl RoadSpec {
    /// The straight road, or `None` for a junction.
    pub fn as_straight(&self) -> Option<&StraightRoadSpec> {
        match self {
            RoadSpec::Straight(road) => Some(road),
            RoadSpec::TJunction(_) => None,
        }
    }

    /// The name of the road form in the YAML: `straight` or `t_junction`.
    pub fn form(&self) -> &'static str {
        match self {
            RoadSpec::Straight(_) => "straight",
            RoadSpec::TJunction(_) => "t_junction",
        }
    }

    /// The straight road, for code that runs after a check that the road is straight.
    ///
    /// # Panics
    /// If the road is a junction.
    pub(crate) fn expect_straight(&self) -> &StraightRoadSpec {
        match self {
            RoadSpec::Straight(road) => road,
            RoadSpec::TJunction(_) => {
                unreachable!(
                    "the exporter rejects a junction road before it reads the straight road"
                )
            }
        }
    }

    /// The width of each lane, in metres.
    pub fn lane_width(&self) -> f64 {
        match self {
            RoadSpec::Straight(road) => road.lane_width,
            RoadSpec::TJunction(junction) => junction.lane_width,
        }
    }

    /// Validate the road specification.
    pub fn validate(&self) -> Result<(), String> {
        match self {
            RoadSpec::Straight(road) => road.validate(),
            RoadSpec::TJunction(junction) => junction.validate(),
        }
    }
}

/// A T-junction preset: a main road from south to north and a stem from the west.
/// Each arm has one lane in each direction, with right-hand traffic.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct TJunctionSpec {
    /// Width of each lane in metres.
    pub lane_width: f64,
    /// Distance in metres from the edge of the far road to the edge of the junction area.
    /// The left turn is a quarter arc of radius `1.5 * lane_width + corner`.
    pub corner: f64,
    /// Length in metres of each arm outside the junction area.
    pub arm_length: f64,
}

impl TJunctionSpec {
    /// A T-junction with lanes of width `lane_width`, the corner distance `corner` and arms of
    /// length `arm_length` (all in metres).
    pub const fn new(lane_width: f64, corner: f64, arm_length: f64) -> Self {
        Self {
            lane_width,
            corner,
            arm_length,
        }
    }

    /// Validate the junction: each value is finite and positive.
    pub fn validate(&self) -> Result<(), String> {
        for (key, value) in [
            ("lane_width", self.lane_width),
            ("corner", self.corner),
            ("arm_length", self.arm_length),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!(
                    "road.t_junction.{key} must be finite and positive, got {value}"
                ));
            }
        }
        Ok(())
    }
}

/// The roles of the actors in the scenario type, from the YAML key `behavior` at the top
/// level. Each key names an actor `id`. The scenario type `pass` reads `passer`, `passed` and
/// `oncoming`. The scenario types `crossing_conflict` and `merge_conflict` read `first` and
/// `second`.
/// [`ScenarioSpec::validate`] rejects each key on each other scenario type.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct ScenarioBehavior {
    /// The actor that passes (scenario type `pass`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub passer: Option<String>,
    /// The actor that the passer passes (scenario type `pass`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub passed: Option<String>,
    /// The actor that comes toward the passer on the opposite path (scenario type `pass`,
    /// optional). If it is set, `constraint_modes` require a `violate` breach of the pair
    /// passer and oncoming actor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub oncoming: Option<String>,
    /// The actor that passes its conflict zone first (scenario types `crossing_conflict` and
    /// `merge_conflict`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first: Option<String>,
    /// The actor that enters its conflict zone a PET after the first actor leaves its zone
    /// (scenario types `crossing_conflict` and `merge_conflict`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub second: Option<String>,
}

impl ScenarioBehavior {
    /// True if the YAML gives no key of `behavior`.
    pub fn is_empty(&self) -> bool {
        self == &Self::default()
    }

    /// True if the YAML gives a key of the scenario type `pass`.
    fn has_pass_key(&self) -> bool {
        self.passer.is_some() || self.passed.is_some() || self.oncoming.is_some()
    }

    /// True if the YAML gives a key of the scenario types `crossing_conflict` and
    /// `merge_conflict`.
    fn has_crossing_key(&self) -> bool {
        self.first.is_some() || self.second.is_some()
    }
}

/// The post-encroachment time (PET) of a pair of actors whose paths cross, in seconds.
///
/// The PET is the time from the step at which the first actor is out of its conflict zone
/// to the step at which the second actor is in its conflict zone. The solver counts it in
/// whole time steps.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PetSpec {
    /// The minimum PET. The solver requires `ceil(min / time_step)` steps or more. It must be
    /// positive.
    pub min: f64,
    /// The maximum PET (optional). The solver permits `floor(max / time_step)` steps or less.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
}

/// Steps closer than this to a whole number count as that whole number. Without it,
/// `1.1 / 0.1 = 11.000000000000002` would round up to 12 steps.
const STEP_TOL: f64 = 1e-9;

/// A time in whole steps of `time_step`, rounded down. A time that is within [`STEP_TOL`] of a
/// step counts as that step: `2.4 / 0.1 = 23.999999999999996` is step 24, not step 23.
pub(crate) fn time_to_steps(time: f64, time_step: f64) -> usize {
    (time / time_step + STEP_TOL).floor().max(0.0) as usize
}

impl PetSpec {
    /// The minimum PET in whole steps of `time_step`: `ceil(min / time_step)`.
    pub fn min_steps(&self, time_step: f64) -> usize {
        (self.min / time_step - STEP_TOL).ceil().max(0.0) as usize
    }

    /// The maximum PET in whole steps of `time_step`: `floor(max / time_step)`.
    pub fn max_steps(&self, time_step: f64) -> Option<usize> {
        self.max.map(|max| time_to_steps(max, time_step))
    }

    /// Validate the PET: `min` is finite and positive, and `max`, if set, gives at least as
    /// many whole steps as `min`.
    fn validate(&self, time_step: f64) -> Result<(), String> {
        if !(self.min.is_finite() && self.min > 0.0) {
            return Err(format!(
                "pet.min must be finite and positive, got {}",
                self.min
            ));
        }
        if let (Some(max), Some(max_steps)) = (self.max, self.max_steps(time_step)) {
            let min_steps = self.min_steps(time_step);
            if !max.is_finite() || max_steps < min_steps {
                return Err(format!(
                    "pet.max {max} gives {max_steps} whole time steps of {time_step} s, fewer \
                     than the {min_steps} steps of pet.min {}",
                    self.min
                ));
            }
        }
        Ok(())
    }
}

/// The message for an actor key that a `t_junction` road does not take. The `path:` key of
/// the actor gives its path, thus the actor has no lane index and no direction of its own.
pub(crate) fn junction_actor_key_error(actor: &str, key: &str) -> String {
    format!(
        "Actor {actor}: a `t_junction` road takes no `{key}`: the `path` key gives the path of \
         each actor. Remove `{key}`; give the start as `distance_to_zone`"
    )
}

/// The message for a `constraint_modes` key that a `t_junction` road does not take.
/// `replacement` is the key of `crossing_conflict` that takes its place.
pub(crate) fn junction_mode_key_error(key: &str, replacement: &str) -> String {
    format!(
        "a `t_junction` road takes no `constraint_modes.{key}`: use \
         `constraint_modes.{replacement}`"
    )
}

/// Single straight road with configurable lanes, widths, and per-lane directions.
///
/// Bidirectional traffic is modeled by assigning `+1` (forward) or `-1` (backward)
/// to each lane in `lane_directions`.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct StraightRoadSpec {
    /// Number of lanes (total, both directions)
    pub num_lanes: usize,

    /// Width of each lane in meters
    pub lane_width: f64,

    /// Direction of each lane: +1 for forward (+x), -1 for backward (-x)
    /// Length must equal num_lanes. If omitted in YAML, every lane is forward.
    /// Example: [1, 1, -1, -1] for 4 lanes (2 forward, 2 backward)
    pub lane_directions: Vec<i32>,

    /// Length of the road in meters (optional, will be calculated if not provided)
    pub road_length: Option<f64>,
}

impl StraightRoadSpec {
    /// A straight road with `num_lanes` lanes of width `lane_width` (m). Each lane is
    /// forward, and the road has no `road_length`: the same values as YAML that gives no
    /// `lane_directions` and no `road_length`.
    pub fn new(num_lanes: usize, lane_width: f64) -> Self {
        Self {
            num_lanes,
            lane_width,
            lane_directions: vec![1; num_lanes],
            road_length: None,
        }
    }

    /// Get the direction of a specific lane
    pub fn get_lane_direction(&self, lane: usize) -> i32 {
        if lane < self.lane_directions.len() {
            self.lane_directions[lane]
        } else {
            // Default: all lanes go forward (backward compatible)
            1
        }
    }

    /// Validate road specification
    pub fn validate(&self) -> Result<(), String> {
        if self.lane_directions.len() != self.num_lanes {
            return Err(format!(
                "lane_directions length ({}) must equal num_lanes ({})",
                self.lane_directions.len(),
                self.num_lanes
            ));
        }

        for (i, &dir) in self.lane_directions.iter().enumerate() {
            if dir != 1 && dir != -1 {
                return Err(format!("lane_directions[{}] = {} must be +1 or -1", i, dir));
            }
        }

        // The xodr exporter (`xodr_exporter::build_lane_section`) maps a scenario lane
        // index `i` to a physical y-position `[i*lane_width, (i+1)*lane_width]` — that
        // mapping is direction-independent (see `cartesian.rs`'s `py = lane*lane_width +
        // lane_width/2`). To place forward lanes on OpenDRIVE's right side (negative ids)
        // and backward lanes on the left (positive ids) while keeping ids consistent with
        // physical y-position, every forward lane must sit at a lower index than every
        // backward lane: `[1,1,-1,-1]` is fine, `[-1,-1,1,1]` and any interleaving such as
        // `[1,-1,1,-1]` are not — the exporter would silently place a lane a full
        // lane-width off from its scenario y-position. Reject rather than emit
        // a road that disagrees with the trajectories driving on it.
        if self
            .lane_directions
            .windows(2)
            .any(|pair| pair[0] == -1 && pair[1] == 1)
        {
            return Err(format!(
                "lane_directions {:?} is not a single forward-then-backward block \
                 (e.g. [1,1,-1,-1]) — once a backward (-1) lane appears, no forward \
                 (+1) lane may follow it. The xodr exporter's right/left lane-id split \
                 assumes this ordering; an interleaved or reversed layout would place \
                 lanes at the wrong y-position. Reorder the road's lanes so every \
                 forward (+1) lane precedes every backward (-1) lane.",
                self.lane_directions
            ));
        }

        if self.num_lanes == 0 {
            return Err("num_lanes must be at least 1".to_string());
        }

        if self.lane_width <= 0.0 {
            return Err("lane_width must be positive".to_string());
        }

        if let Some(length) = self.road_length {
            if length <= 0.0 {
                return Err("road_length must be positive".to_string());
            }
        }

        Ok(())
    }
}

/// The most lanes that a straight road can have. A larger value is a parse error, before the
/// lane list is allocated.
const MAX_NUM_LANES: usize = 32;

/// The YAML shape of [`RoadSpec`]. An omitted `lane_directions` depends on
/// `num_lanes`, which a serde field default cannot read, so it is filled here.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct RoadSpecInput {
    #[serde(skip_serializing_if = "Option::is_none")]
    num_lanes: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    lane_width: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    lane_directions: Option<Vec<i32>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    road_length: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    t_junction: Option<TJunctionSpec>,
}

impl TryFrom<RoadSpecInput> for RoadSpec {
    type Error = String;

    fn try_from(input: RoadSpecInput) -> Result<Self, String> {
        if let Some(junction) = input.t_junction {
            let straight_keys = [
                ("num_lanes", input.num_lanes.is_some()),
                ("lane_width", input.lane_width.is_some()),
                ("lane_directions", input.lane_directions.is_some()),
                ("road_length", input.road_length.is_some()),
            ];
            if let Some((key, _)) = straight_keys.iter().find(|(_, set)| *set) {
                return Err(format!(
                    "road: `t_junction` and `{key}` cannot be in one road; \
                     put the lane width in `t_junction.lane_width`"
                ));
            }
            return Ok(RoadSpec::TJunction(junction));
        }
        let num_lanes = input
            .num_lanes
            .ok_or("road: missing field `num_lanes` (or give `t_junction`)")?;
        if num_lanes > MAX_NUM_LANES {
            return Err(format!(
                "road: num_lanes {num_lanes} is above the limit of {MAX_NUM_LANES}"
            ));
        }
        let lane_width = input
            .lane_width
            .ok_or("road: missing field `lane_width` (or give `t_junction`)")?;
        // `StraightRoadSpec::new` holds the default: an omitted `lane_directions` means
        // all lanes forward (backward compatible).
        let mut road = StraightRoadSpec::new(num_lanes, lane_width);
        if let Some(lane_directions) = input.lane_directions {
            road.lane_directions = lane_directions;
        }
        road.road_length = input.road_length;
        Ok(RoadSpec::Straight(road))
    }
}

impl From<RoadSpec> for RoadSpecInput {
    fn from(road: RoadSpec) -> Self {
        match road {
            RoadSpec::Straight(road) => RoadSpecInput {
                num_lanes: Some(road.num_lanes),
                lane_width: Some(road.lane_width),
                lane_directions: Some(road.lane_directions),
                road_length: road.road_length,
                t_junction: None,
            },
            RoadSpec::TJunction(junction) => RoadSpecInput {
                num_lanes: None,
                lane_width: None,
                lane_directions: None,
                road_length: None,
                t_junction: Some(junction),
            },
        }
    }
}

/// Specification of a single actor (ego vehicle, NPC vehicle, or pedestrian).
///
/// Position and speed can be fixed values or ranges; ranges let the Z3 solver
/// choose concrete values that satisfy all constraints.
///
/// The YAML gives the start of the actor in one of two forms. On a straight road, the actor
/// has `lane` and `position`, and the optional `path`. On a `t_junction` road, the scenario
/// type gives the path of the actor, and the actor has `distance_to_zone` and neither `lane`
/// nor `position`. The YAML reader accepts both forms, so that a wrong key or value in either form
/// keeps its line and column.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(try_from = "ActorSpecInput", into = "ActorSpecInput")]
#[non_exhaustive]
pub struct ActorSpec {
    /// Identifier of the actor. The output trajectory has the same `id`.
    pub id: String,
    /// Role of the actor.
    pub role: ActorRole,
    /// Index of the lane at the start, from 0. Lane 0 has the lowest y. On a `t_junction`
    /// road the actor has one lane across its path, and the value is 0.
    pub lane: usize,
    /// Longitudinal position x at the start (m). On a `t_junction` road the value is the `s`
    /// on the path of the actor. The parser sets it from `distance_to_zone`.
    pub position: ValueOrRange,
    /// The distance (m) along the path of the actor from its start to the start of its
    /// conflict zone, as a value or `[min, max]`. It is `Some` for an actor on a `t_junction`
    /// road, and `None` on a straight road.
    pub distance_to_zone: Option<ValueOrRange>,
    /// Speed at `t = 0` (m/s), as a magnitude. The YAML key is `initial_speed`. The sign of
    /// the velocity comes from the path of the actor. For a pedestrian, this is the crossing
    /// speed, capped at the pedestrian
    /// limit of its walking mode.
    pub initial_speed: ValueOrRange,
    /// Bounds of the acceleration (m/s²) at each step. For a vehicle, the bounds apply to
    /// the longitudinal acceleration. For a pedestrian, they apply to both axes, clamped
    /// to `rules.pedestrian_acceleration`.
    pub acceleration: ValueOrRange,
    /// Optional bounds of the speed (m/s) at every step, from `t = 0` to the horizon.
    /// The speed is along the path, so it is a magnitude. The YAML value
    /// is `[min, max]`, or one number `v` for `[v, v]`.
    ///
    /// Without this key, only `initial_speed` bounds the speed, and only at `t = 0`.
    /// The `initial_speed` range must be inside `speed_limits`. A pedestrian cannot
    /// have this key: its crossing speed comes from `initial_speed` and `walking_mode`.
    /// This bound is always a hard constraint on one actor. It is not related to the
    /// spec-wide `max_velocity` and `min_velocity`.
    pub speed_limits: Option<ValueOrRange>,
    /// The path of the actor, from the YAML key `path`. `None` if the YAML gives no key. On a
    /// straight road the start lane then gives the path: `road_fwd` for a lane with
    /// `lane_directions` +1, and `road_bwd` for -1. On a `t_junction` road the scenario type
    /// gives the path, and the key must name that path.
    pub path: Option<crate::road::PathId>,
    /// The behavior keys of the actor, from the YAML key `behavior`. Only a pedestrian can
    /// set them.
    pub behavior: ActorBehavior,
    /// Lane change configurations (multiple sequential lane changes supported)
    /// Empty vec means no lane changes. Presence in vec implies enabled.
    pub lane_changes: Vec<LaneChangeConfig>,
    /// Bicycle model parameters (optional, overrides scenario-level bicycle_config)
    pub bicycle_params: Option<BicycleParams>,
    /// Optional size of the actor. Without this key, a vehicle is 4.5 x 1.8 x 1.4 m and a
    /// pedestrian is 0.6 x 0.6 x 1.8 m. Each value must be finite and positive. The output
    /// trajectory carries the size, and the OpenSCENARIO export writes it. The solver does
    /// not read it.
    pub dimensions: Option<ActorDimensions>,
}

/// The YAML shape of [`ActorSpec`]. A key of the start is absent in one of the two forms,
/// and a serde field default cannot tell which form the actor has. The conversion
/// to [`ActorSpec`] checks that each actor gives the keys of one form.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct ActorSpecInput {
    id: String,
    role: ActorRole,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    lane: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    position: Option<ValueOrRange>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    distance_to_zone: Option<ValueOrRange>,
    initial_speed: ValueOrRange,
    acceleration: ValueOrRange,
    #[serde(default)]
    speed_limits: Option<ValueOrRange>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    path: Option<crate::road::PathId>,
    #[serde(default)]
    behavior: ActorBehavior,
    #[serde(default)]
    lane_changes: Vec<LaneChangeConfig>,
    #[serde(default)]
    bicycle_params: Option<BicycleParams>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    dimensions: Option<ActorDimensions>,
}

impl TryFrom<ActorSpecInput> for ActorSpec {
    type Error = String;

    fn try_from(input: ActorSpecInput) -> Result<Self, String> {
        let id = &input.id;
        let keys = [
            ("lane", input.lane.is_some()),
            ("position", input.position.is_some()),
        ];
        let (lane, position) = if input.distance_to_zone.is_some() {
            if let Some((key, _)) = keys.iter().find(|(_, set)| *set) {
                return Err(junction_actor_key_error(id, key));
            }
            (0, ValueOrRange::Value(0.0))
        } else {
            let missing: Vec<&str> = keys
                .iter()
                .filter(|(_, set)| !set)
                .map(|(key, _)| *key)
                .collect();
            match (input.lane, input.position) {
                (Some(lane), Some(position)) => (lane, position),
                _ if missing.len() == keys.len() => {
                    return Err(format!(
                        "Actor {id}: a `t_junction` road needs `distance_to_zone`, the \
                         distance in metres from the start of the actor to its conflict zone \
                         (a number or [min, max]); a straight road needs `lane` and \
                         `position`"
                    ));
                }
                _ => return Err(format!("Actor {id}: missing field `{}`", missing[0])),
            }
        };
        Ok(ActorSpec {
            id: input.id,
            role: input.role,
            lane,
            position,
            distance_to_zone: input.distance_to_zone,
            initial_speed: input.initial_speed,
            acceleration: input.acceleration,
            speed_limits: input.speed_limits,
            path: input.path,
            behavior: input.behavior,
            lane_changes: input.lane_changes,
            bicycle_params: input.bicycle_params,
            dimensions: input.dimensions,
        })
    }
}

impl From<ActorSpec> for ActorSpecInput {
    fn from(actor: ActorSpec) -> Self {
        let on_junction = actor.distance_to_zone.is_some();
        ActorSpecInput {
            id: actor.id,
            role: actor.role,
            lane: (!on_junction).then_some(actor.lane),
            position: (!on_junction).then_some(actor.position),
            distance_to_zone: actor.distance_to_zone,
            initial_speed: actor.initial_speed,
            acceleration: actor.acceleration,
            speed_limits: actor.speed_limits,
            path: actor.path,
            behavior: actor.behavior,
            lane_changes: actor.lane_changes,
            bicycle_params: actor.bicycle_params,
            dimensions: actor.dimensions,
        }
    }
}

impl ActorSpec {
    /// An actor with the keys that YAML on a straight road must give. Each optional key has
    /// the value of YAML that does not give it.
    ///
    /// For an actor on a `t_junction` road, give `lane` 0 and set
    /// [`distance_to_zone`](Self::distance_to_zone). The generate functions then set
    /// `position` from it.
    pub fn new(
        id: String,
        role: ActorRole,
        lane: usize,
        position: ValueOrRange,
        initial_speed: ValueOrRange,
        acceleration: ValueOrRange,
    ) -> Self {
        Self {
            id,
            role,
            lane,
            position,
            distance_to_zone: None,
            initial_speed,
            acceleration,
            speed_limits: None,
            path: None,
            behavior: ActorBehavior::default(),
            lane_changes: Vec::new(),
            bicycle_params: None,
            dimensions: None,
        }
    }

    /// The size of the actor: `dimensions`, or the default for the role.
    pub fn resolved_dimensions(&self) -> ActorDimensions {
        self.dimensions
            .unwrap_or_else(|| ActorDimensions::default_for(self.role))
    }
}

/// The walking mode of a pedestrian, from the YAML key `behavior.walking_mode`. The mode sets
/// the speed limit of the pedestrian. Without the key, the pedestrian walks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum WalkingMode {
    /// YAML `walk`. The speed limit is `rules.pedestrian_walk_speed`.
    Walk,
    /// YAML `run`. The speed limit is `rules.pedestrian_run_speed`.
    Run,
    /// YAML `hesitate`. The speed limit is the walk limit, and the pedestrian nearly stops at
    /// one step in the middle of the scenario.
    Hesitate,
}

/// The crossing direction of a pedestrian, from the YAML key `behavior.direction`. The two
/// sides are the sides of the ego on its path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum CrossingDirection {
    /// YAML `left_to_right`: from the left of the ego to its right.
    LeftToRight,
    /// YAML `right_to_left`: from the right of the ego to its left.
    RightToLeft,
}

/// The behavior keys of one actor, from the YAML key `behavior` of the actor. Only a
/// pedestrian can set them. Each key is optional.
///
/// A YAML key that is not a field of this type is a parse error. Make a new value with
/// `Default`, then set the fields.
///
/// # Example
/// ```
/// use scenario_weaver::dsl::types::{ActorBehavior, CrossingDirection, WalkingMode};
///
/// let mut behavior = ActorBehavior::default();
/// behavior.walking_mode = Some(WalkingMode::Run);
/// behavior.direction = Some(CrossingDirection::LeftToRight);
/// assert_eq!(behavior.direction, Some(CrossingDirection::LeftToRight));
/// ```
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
#[non_exhaustive]
pub struct ActorBehavior {
    /// The walking mode, from `behavior.walking_mode`. `None` means walk.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub walking_mode: Option<WalkingMode>,
    /// The crossing direction, from `behavior.direction`. The scenario type
    /// `pedestrian_crossing` requires it. Without it, the pedestrian starts on the right of
    /// the ego, as for [`CrossingDirection::RightToLeft`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction: Option<CrossingDirection>,
}

/// The YAML keys of [`ActorBehavior`].
const ACTOR_BEHAVIOR_KEYS: &[&str] = &["walking_mode", "direction"];

/// A hand-written reader, so that the removed key `speed_retention` gives an error that names
/// its replacement, and the unknown-key error lists only `ACTOR_BEHAVIOR_KEYS`.
impl<'de> Deserialize<'de> for ActorBehavior {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        struct ActorBehaviorVisitor;

        impl<'de> Visitor<'de> for ActorBehaviorVisitor {
            type Value = ActorBehavior;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(
                    f,
                    "a mapping with the keys {}",
                    ACTOR_BEHAVIOR_KEYS.join(", ")
                )
            }

            fn visit_map<A>(self, mut map: A) -> Result<Self::Value, A::Error>
            where
                A: MapAccess<'de>,
            {
                let mut behavior = ActorBehavior::default();
                while let Some(key) = map.next_key::<String>()? {
                    match key.as_str() {
                        "walking_mode" => {
                            if behavior.walking_mode.replace(map.next_value()?).is_some() {
                                return Err(de::Error::duplicate_field("walking_mode"));
                            }
                        }
                        "direction" => {
                            if behavior.direction.replace(map.next_value()?).is_some() {
                                return Err(de::Error::duplicate_field("direction"));
                            }
                        }
                        "speed_retention" => {
                            return Err(de::Error::custom(REMOVED_SPEED_RETENTION));
                        }
                        other => return Err(de::Error::unknown_field(other, ACTOR_BEHAVIOR_KEYS)),
                    }
                }
                Ok(behavior)
            }
        }

        deserializer.deserialize_map(ActorBehaviorVisitor)
    }
}

/// Root configuration parsed from a YAML scenario file.
///
/// Contains all information needed to generate one or more concrete scenarios:
/// actors, road geometry, timing, safety thresholds, constraint modes, and
/// coordinate system selection.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct ScenarioSpec {
    /// Type of the scenario.
    pub scenario_type: ScenarioType,
    /// Length of one time step (s). It must be at least [`MIN_TIME_STEP`].
    pub time_step: f64,
    /// Total duration of the scenario (s). It must be at most [`MAX_DURATION`].
    pub duration: f64,
    /// The actors. The spec must have exactly one ego actor.
    pub actors: Vec<ActorSpec>,
    /// Minimum time-to-collision (s). It must be positive. A straight road needs this key.
    /// On a `t_junction` road only `merge_conflict` takes it (optional); else its value is
    /// `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_ttc: Option<f64>,
    /// Minimum longitudinal distance (m). It must be positive. A straight road needs this
    /// key. On a `t_junction` road only `merge_conflict` takes it (required); else its value
    /// is `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_distance: Option<f64>,
    /// Road specification (optional, for bidirectional traffic)
    #[serde(default)]
    pub road: Option<RoadSpec>,
    /// Number of scenarios to generate. It must be at least 1. The CLI uses this value
    /// if `--num` is not given. The library functions do not read it for the count.
    pub num_scenarios: usize,
    /// Constraint enforcement modes (optional, defaults to enforce_all)
    #[serde(default)]
    pub constraint_modes: ConstraintModes,
    /// Optional global maximum acceleration (m/s²). The validator reports it. It is not a constraint.
    #[serde(default)]
    pub max_acceleration: Option<f64>,
    /// Optional global maximum deceleration (m/s², negative). The validator reports it. It is not a constraint.
    #[serde(default)]
    pub max_deceleration: Option<f64>,
    /// Optimization target (optional, defaults to None for backward compatibility)
    /// When set, uses Z3 Optimize instead of Solver to find optimal scenarios
    #[serde(default)]
    pub optimization_target: OptimizationTarget,
    /// Optimizer target for one pair of actors (optional). See [`OptimizeSpec`].
    /// A spec cannot set both this key and `optimization_target`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimize: Option<OptimizeSpec>,
    /// Optional maximum velocity constraint (m/s)
    #[serde(default)]
    pub max_velocity: Option<f64>,
    /// Optional minimum velocity constraint (m/s)
    #[serde(default)]
    pub min_velocity: Option<f64>,
    /// Optional minimum lateral distance constraint (m)
    #[serde(default)]
    pub min_lateral_distance: Option<f64>,
    /// Optional maximum relative velocity constraint (m/s)
    #[serde(default)]
    pub max_relative_velocity: Option<f64>,
    /// Maximum lateral acceleration during lane changes (m/s²)
    /// Default: 2.0 m/s² for comfortable driving
    #[serde(default = "default_max_lateral_acceleration")]
    pub max_lateral_acceleration: f64,
    /// Coordinate system (default: Cartesian)
    #[serde(default)]
    pub coordinate_system: CoordinateSystem,
    /// Bicycle model configuration (optional, provides default parameters for all actors)
    #[serde(default)]
    pub bicycle_config: Option<BicycleConfig>,
    /// Behaviour rules that decide which scenarios exist (optional). Each key has a default.
    #[serde(default)]
    pub rules: RulesSpec,
    /// The post-encroachment time of the actors whose paths cross or merge (optional). The
    /// scenario types `crossing_conflict` and `merge_conflict` require it, and the other
    /// scenario types reject it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pet: Option<PetSpec>,
    /// The roles of the actors (optional). The scenario type `pass` requires
    /// `behavior.passer` and `behavior.passed`, and permits `behavior.oncoming`. The scenario
    /// types `crossing_conflict` and `merge_conflict` require `behavior.first` and
    /// `behavior.second`. Each other scenario type rejects the keys of these types.
    #[serde(default, skip_serializing_if = "ScenarioBehavior::is_empty")]
    pub behavior: ScenarioBehavior,
}

/// Behaviour rules of the `rules:` block of a scenario YAML.
///
/// Each rule decides which scenarios exist. Each key is optional. The default of
/// each key is the value that the code used before the block existed, so a spec
/// with no `rules:` block gives the same scenarios as before.
/// [`ScenarioSpec::validate`] rejects a value that is out of its range.
#[derive(Debug, Clone, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields, default)]
#[non_exhaustive]
pub struct RulesSpec {
    /// Fraction of the distance at the lowest declared speed that each vehicle must
    /// cover over the scenario (default 0.5). Valid range: 0 to 1. A value above 1
    /// asks a vehicle to travel farther than its own declared speed gives.
    pub forward_progress_fraction: f64,
    /// Fraction of the lowest declared speed that each vehicle must have at the final
    /// step (default 0.5). Valid range: 0 to 1. A value above 1 asks a vehicle to end
    /// faster than it started.
    pub terminal_speed_fraction: f64,
    /// Lateral speed limit as a fraction of the longitudinal speed: `|vy| <= k * |vx|`
    /// (default 0.15). Valid range: above 0 to 0.3. The bicycle model also uses it as
    /// the heading bound `atan(k)` and replaces `sin(theta)` with `theta`. Above 0.3 (a
    /// heading of 16.7 degrees) that error is more than 1.4 %.
    pub lateral_velocity_ratio: f64,
    /// Absolute limit of the lateral speed of a vehicle (m/s, default 2.0). Valid
    /// range: above 0 to 5. A lane change of one lane over 3 s needs about 1.2 m/s.
    /// Above 5 m/s a car is not in a lane change but in a spin.
    pub max_lateral_speed: f64,
    /// Highest speed of a pedestrian with `walking_mode: walk` (m/s, default 2.0).
    /// Valid range: above 0, and not above `pedestrian_run_speed`.
    pub pedestrian_walk_speed: f64,
    /// Highest speed of a pedestrian with `walking_mode: run` (m/s, default 5.0).
    /// Valid range: above 0 to 12, which is above the speed of the fastest sprinter.
    pub pedestrian_run_speed: f64,
    /// Highest acceleration and deceleration of a pedestrian (m/s², default 1.0).
    /// Valid range: above 0 to 5. A pedestrian cannot accelerate harder than this.
    pub pedestrian_acceleration: f64,
    /// Divisors of `min_distance` for the pedestrian safety box, `[longitudinal,
    /// lateral]` (default `[2.0, 1.5]`). Valid range: each from 1 to 10. A divisor
    /// below 1 makes the box larger than `min_distance`, so the box would no longer
    /// be part of the `min_distance` rule.
    pub pedestrian_box_divisors: [f64; 2],
    /// Road length per second of scenario duration (m/s, default 30.0). The road has
    /// the length `duration * road_length_per_second` when `road.road_length` is not
    /// set. Valid range: above 0 to 100.
    pub road_length_per_second: f64,
    /// Width of the sidewalk strip on each side of the road (m, default 2.0). Valid
    /// range: above 0 to 10.
    pub sidewalk_width: f64,
    /// Levels of the TTC ladder (s) that the `minimize_ttc` and `maximize_ttc` objectives
    /// use (default: 21 levels from 0.25 to 60). Valid: not empty, each level above 0,
    /// and strictly increasing. The objective value is a bound on the TTC that is exact
    /// only on a level. A finer ladder gives a tighter bound and a larger problem. Both
    /// forms of the optimizer (`optimize:` and `optimization_target`) and the CLI
    /// `--optimize` flag read this key.
    pub ttc_levels: Vec<f64>,
    /// Width of a reference-speed bucket in the bicycle model (m/s, default 5.0). Valid
    /// range: above 0 to 50. A narrower bucket gives a smaller linearisation error of
    /// `vy = v * theta` and one more Bool for each bucket and lane-change step.
    pub bicycle_speed_bucket_width: f64,
    /// Highest number of speed buckets for one actor in the bicycle model (default 8).
    /// Valid range: 1 to 64. If the speed range of the actor needs more buckets, the
    /// buckets become wider than `bicycle_speed_bucket_width`.
    pub bicycle_max_speed_buckets: usize,
    /// Highest lateral acceleration of a vehicle on a curved segment of its path (m/s²,
    /// default 3.0, the limit of UN Regulation No. 79 for a lane-keeping function of a car).
    /// On a segment of curvature `κ` the speed along the path is at most
    /// `sqrt(curve_lateral_acceleration / |κ|)`. Valid range: above 0 to 10, which is about
    /// the friction limit of a tyre on a dry road. A straight road has no curved segment, so
    /// this key does not change its scenarios.
    pub curve_lateral_acceleration: f64,
}

impl Default for RulesSpec {
    fn default() -> Self {
        Self {
            forward_progress_fraction: MIN_FORWARD_PROGRESS_FRACTION,
            terminal_speed_fraction: TERMINAL_SPEED_FRACTION,
            lateral_velocity_ratio: DEFAULT_LATERAL_VELOCITY_RATIO,
            max_lateral_speed: DEFAULT_MAX_LATERAL_SPEED,
            pedestrian_walk_speed: PEDESTRIAN_WALK_MAX_SPEED,
            pedestrian_run_speed: PEDESTRIAN_RUN_MAX_SPEED,
            pedestrian_acceleration: PEDESTRIAN_MAX_ACCELERATION,
            pedestrian_box_divisors: [
                DEFAULT_PEDESTRIAN_BOX_LONGITUDINAL_DIVISOR,
                DEFAULT_PEDESTRIAN_BOX_LATERAL_DIVISOR,
            ],
            road_length_per_second: DEFAULT_ROAD_LENGTH_PER_SECOND,
            sidewalk_width: crate::solver::encoder::SIDEWALK_WIDTH,
            ttc_levels: DEFAULT_TTC_LEVELS.to_vec(),
            bicycle_speed_bucket_width: DEFAULT_BICYCLE_SPEED_BUCKET_WIDTH,
            bicycle_max_speed_buckets: DEFAULT_BICYCLE_MAX_SPEED_BUCKETS,
            curve_lateral_acceleration: DEFAULT_CURVE_LATERAL_ACCELERATION,
        }
    }
}

impl RulesSpec {
    /// Check each rule against its valid range.
    fn validate(&self) -> Result<(), String> {
        fn check(name: &str, value: f64, valid: bool, range: &str) -> Result<(), String> {
            if valid {
                Ok(())
            } else {
                Err(format!("rules.{name} must be {range}, got {value}"))
            }
        }
        check(
            "forward_progress_fraction",
            self.forward_progress_fraction,
            (0.0..=1.0).contains(&self.forward_progress_fraction),
            "within [0, 1]",
        )?;
        check(
            "terminal_speed_fraction",
            self.terminal_speed_fraction,
            (0.0..=1.0).contains(&self.terminal_speed_fraction),
            "within [0, 1]",
        )?;
        check(
            "lateral_velocity_ratio",
            self.lateral_velocity_ratio,
            self.lateral_velocity_ratio > 0.0 && self.lateral_velocity_ratio <= 0.3,
            "above 0 and at most 0.3 (the bicycle model needs a small heading)",
        )?;
        check(
            "max_lateral_speed",
            self.max_lateral_speed,
            self.max_lateral_speed > 0.0 && self.max_lateral_speed <= 5.0,
            "above 0 and at most 5 m/s",
        )?;
        check(
            "pedestrian_run_speed",
            self.pedestrian_run_speed,
            self.pedestrian_run_speed > 0.0 && self.pedestrian_run_speed <= 12.0,
            "above 0 and at most 12 m/s",
        )?;
        check(
            "pedestrian_walk_speed",
            self.pedestrian_walk_speed,
            self.pedestrian_walk_speed > 0.0
                && self.pedestrian_walk_speed <= self.pedestrian_run_speed,
            "above 0 and at most pedestrian_run_speed",
        )?;
        check(
            "pedestrian_acceleration",
            self.pedestrian_acceleration,
            self.pedestrian_acceleration > 0.0 && self.pedestrian_acceleration <= 5.0,
            "above 0 and at most 5 m/s²",
        )?;
        for (name, divisor) in ["longitudinal", "lateral"]
            .iter()
            .zip(self.pedestrian_box_divisors)
        {
            check(
                &format!("pedestrian_box_divisors ({name})"),
                divisor,
                (1.0..=10.0).contains(&divisor),
                "within [1, 10]",
            )?;
        }
        check(
            "road_length_per_second",
            self.road_length_per_second,
            self.road_length_per_second > 0.0 && self.road_length_per_second <= 100.0,
            "above 0 and at most 100 m/s",
        )?;
        check(
            "sidewalk_width",
            self.sidewalk_width,
            self.sidewalk_width > 0.0 && self.sidewalk_width <= 10.0,
            "above 0 and at most 10 m",
        )?;
        if self.ttc_levels.is_empty() {
            return Err("rules.ttc_levels must not be empty".to_string());
        }
        if !(self.ttc_levels[0] > 0.0
            && self.ttc_levels.iter().all(|level| level.is_finite())
            && self.ttc_levels.windows(2).all(|pair| pair[0] < pair[1]))
        {
            return Err(format!(
                "rules.ttc_levels must be positive and strictly increasing, got {:?}",
                self.ttc_levels
            ));
        }
        check(
            "bicycle_speed_bucket_width",
            self.bicycle_speed_bucket_width,
            self.bicycle_speed_bucket_width > 0.0 && self.bicycle_speed_bucket_width <= 50.0,
            "above 0 and at most 50 m/s",
        )?;
        if !(1..=64).contains(&self.bicycle_max_speed_buckets) {
            return Err(format!(
                "rules.bicycle_max_speed_buckets must be within [1, 64], got {}",
                self.bicycle_max_speed_buckets
            ));
        }
        check(
            "curve_lateral_acceleration",
            self.curve_lateral_acceleration,
            self.curve_lateral_acceleration > 0.0 && self.curve_lateral_acceleration <= 10.0,
            "above 0 and at most 10 m/s²",
        )?;
        Ok(())
    }
}

/// Default maximum lateral acceleration for lane changes
fn default_max_lateral_acceleration() -> f64 {
    2.0 // 2.0 m/s² - comfortable driving
}

/// A numeric value that is either fixed or a `[min, max]` range for the solver to explore.
///
/// `Deserialize` is hand-written rather than derived from
/// `#[serde(untagged)]`. The derived untagged form buffers the value into a
/// generic `Content` tree and retries each variant against it, which loses
/// the original deserializer's position tracking — `initial_speed: "fast"` used to
/// report `data did not match any variant of untagged enum ValueOrRange` at
/// the line/column of the *start of the actor mapping*, not the `initial_speed:` key,
/// and named an internal type the user has never heard of. Visiting the value
/// directly (no buffering) keeps the deserializer's real position, and a
/// custom `expecting` message states the accepted shapes in DSL terms instead
/// of the type name.
#[derive(Debug, Clone, Serialize)]
#[serde(untagged)]
pub enum ValueOrRange {
    /// Exact value (encoded as an equality constraint in Z3).
    Value(f64),
    /// Inclusive range `[min, max]` (encoded as inequality constraints in Z3).
    Range([f64; 2]), // [min, max]
}

impl<'de> Deserialize<'de> for ValueOrRange {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        struct ValueOrRangeVisitor;

        impl<'de> Visitor<'de> for ValueOrRangeVisitor {
            type Value = ValueOrRange;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, "a number, or a two-element [min, max] array")
            }

            fn visit_f64<E>(self, v: f64) -> Result<Self::Value, E>
            where
                E: de::Error,
            {
                Ok(ValueOrRange::Value(v))
            }

            fn visit_i64<E>(self, v: i64) -> Result<Self::Value, E>
            where
                E: de::Error,
            {
                #[allow(clippy::cast_precision_loss)]
                Ok(ValueOrRange::Value(v as f64))
            }

            fn visit_u64<E>(self, v: u64) -> Result<Self::Value, E>
            where
                E: de::Error,
            {
                #[allow(clippy::cast_precision_loss)]
                Ok(ValueOrRange::Value(v as f64))
            }

            fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
            where
                A: SeqAccess<'de>,
            {
                let min: f64 = seq.next_element()?.ok_or_else(|| {
                    de::Error::invalid_length(0, &"a two-element [min, max] array")
                })?;
                let max: f64 = seq.next_element()?.ok_or_else(|| {
                    de::Error::invalid_length(1, &"a two-element [min, max] array")
                })?;
                if seq.next_element::<f64>()?.is_some() {
                    return Err(de::Error::invalid_length(
                        3,
                        &"a two-element [min, max] array",
                    ));
                }
                Ok(ValueOrRange::Range([min, max]))
            }
        }

        deserializer.deserialize_any(ValueOrRangeVisitor)
    }
}

impl ValueOrRange {
    /// Get minimum value
    pub fn min(&self) -> f64 {
        match self {
            ValueOrRange::Value(v) => *v,
            ValueOrRange::Range([min, _]) => *min,
        }
    }

    /// Get maximum value
    pub fn max(&self) -> f64 {
        match self {
            ValueOrRange::Value(v) => *v,
            ValueOrRange::Range([_, max]) => *max,
        }
    }

    /// Check if this is a fixed value
    pub fn is_fixed(&self) -> bool {
        matches!(self, ValueOrRange::Value(_))
    }
}

/// Reject a key that the role of the actor does not read. Without this check the solver drops
/// the key and gives no warning.
fn validate_actor_keys_for_role(actor: &ActorSpec) -> Result<(), String> {
    let id = &actor.id;
    if actor.role == ActorRole::Pedestrian {
        if !actor.lane_changes.is_empty() {
            return Err(format!(
                "Actor {id}: a pedestrian takes no `lane_changes`: the solver does not read them"
            ));
        }
        if actor.bicycle_params.is_some() {
            return Err(format!(
                "Actor {id}: a pedestrian takes no `bicycle_params`: only vehicles use the \
                 bicycle model"
            ));
        }
    } else {
        let behavior = &actor.behavior;
        let keys = [
            ("walking_mode", behavior.walking_mode.is_some()),
            ("direction", behavior.direction.is_some()),
        ];
        for (key, set) in keys {
            if set {
                return Err(format!(
                    "Actor {id}: behavior.{key} applies to a pedestrian only: the solver does \
                     not read it for a vehicle"
                ));
            }
        }
    }
    Ok(())
}

/// Check the `speed_limits` of `actor`. The encoder reads them as two constant bounds on
/// the along-track speed at every step, so a bad value gives an UNSAT spec, not an error
/// that names the key. These checks give that error.
fn validate_speed_limits(actor: &ActorSpec, limits: &ValueOrRange) -> Result<(), String> {
    let id = &actor.id;
    if actor.role == ActorRole::Pedestrian {
        return Err(format!(
            "Actor {id}: speed_limits is not supported for pedestrians. The crossing \
             speed of a pedestrian comes from initial_speed and walking_mode"
        ));
    }
    let (min, max) = (limits.min(), limits.max());
    if !min.is_finite() || !max.is_finite() || min < 0.0 || min > max {
        return Err(format!(
            "Actor {id}: speed_limits must be finite with 0 <= min <= max, got [{min}, {max}]"
        ));
    }
    let (start_min, start_max) = (actor.initial_speed.min(), actor.initial_speed.max());
    if start_min < min || start_max > max {
        return Err(format!(
            "Actor {id}: initial_speed [{start_min}, {start_max}] must be inside \
             speed_limits [{min}, {max}]"
        ));
    }
    Ok(())
}

/// Check the `dimensions` of the actor `id`: each value must be finite and positive.
fn validate_dimensions(id: &str, size: &ActorDimensions) -> Result<(), String> {
    for (name, value) in [
        ("length", size.length),
        ("width", size.width),
        ("height", size.height),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(format!(
                "Actor {id}: dimensions.{name} must be finite and positive, got {value}"
            ));
        }
    }
    Ok(())
}

impl ScenarioSpec {
    /// The `min_ttc` of a spec on a straight road.
    ///
    /// # Errors
    /// `InvalidSpec` if the spec has no `min_ttc`. A validated straight spec has it.
    pub(crate) fn straight_min_ttc(&self) -> crate::error::Result<f64> {
        self.min_ttc.ok_or_else(|| {
            crate::error::ScenarioGenError::InvalidSpec("missing field `min_ttc`".to_string())
        })
    }

    /// The `min_distance` of a spec on a straight road.
    ///
    /// # Errors
    /// `InvalidSpec` if the spec has no `min_distance`. A validated straight spec has it.
    pub(crate) fn straight_min_distance(&self) -> crate::error::Result<f64> {
        self.min_distance.ok_or_else(|| {
            crate::error::ScenarioGenError::InvalidSpec("missing field `min_distance`".to_string())
        })
    }

    /// Get the ego actor (expects exactly one)
    pub fn ego(&self) -> Result<&ActorSpec, String> {
        self.actors
            .iter()
            .find(|a| a.role == ActorRole::Ego)
            .ok_or_else(|| "No ego actor found".to_string())
    }

    /// Get all NPC actors (includes pedestrians)
    pub fn npcs(&self) -> Vec<&ActorSpec> {
        self.actors
            .iter()
            .filter(|a| a.role == ActorRole::Npc || a.role == ActorRole::Pedestrian)
            .collect()
    }

    /// Get actor by ID
    pub fn get_actor(&self, id: &str) -> Option<&ActorSpec> {
        self.actors.iter().find(|a| a.id == id)
    }

    /// Get lane width (3.5 m when the spec has no road)
    pub fn get_lane_width(&self) -> f64 {
        self.road.as_ref().map_or(3.5, RoadSpec::lane_width)
    }

    /// Get lane direction (backward compatible)
    /// Returns +1 for forward lanes, -1 for backward lanes. A spec with no straight road
    /// gives +1.
    pub fn get_lane_direction(&self, lane: usize) -> i32 {
        self.straight_road()
            .map_or(1, |r| r.get_lane_direction(lane)) // Default: all forward
    }

    /// Get number of lanes (backward compatible). A spec with no straight road gives 2.
    pub fn get_num_lanes(&self) -> usize {
        self.straight_road().map_or(2, |r| r.num_lanes) // Default: 2 lanes
    }

    /// The straight road of the spec, or `None` for no road or a junction.
    fn straight_road(&self) -> Option<&StraightRoadSpec> {
        self.road.as_ref().and_then(RoadSpec::as_straight)
    }

    /// Get bicycle parameters for an actor (uses actor-specific params or scenario defaults)
    pub fn get_bicycle_params(&self, actor: &ActorSpec) -> Option<BicycleParams> {
        actor
            .bicycle_params
            .clone()
            .or_else(|| self.bicycle_config.as_ref().map(|cfg| cfg.to_params()))
    }

    /// The optimizer target that generation uses: the target of `optimize` if the spec
    /// has that key, else `optimization_target`.
    ///
    /// [`OptimizationTarget::None`] selects the plain solver. Call [`Self::validate`]
    /// first: a direction that `optimize` does not support also gives `None`.
    pub fn resolved_optimization_target(&self) -> OptimizationTarget {
        match &self.optimize {
            Some(optimize) => optimize.target().unwrap_or(OptimizationTarget::None),
            None => self.optimization_target,
        }
    }

    /// The pairs of actor ids that the optimizer objective reads: the pair of
    /// `optimize`, or each pair of actors in spec order if the spec has no `optimize`.
    pub(crate) fn optimization_pairs(&self) -> Vec<(String, String)> {
        if let Some(optimize) = &self.optimize {
            return vec![(optimize.actors[0].clone(), optimize.actors[1].clone())];
        }
        let ids: Vec<&String> = self.actors.iter().map(|a| &a.id).collect();
        let mut pairs = Vec::new();
        for i in 0..ids.len() {
            for j in (i + 1)..ids.len() {
                pairs.push((ids[i].clone(), ids[j].clone()));
            }
        }
        pairs
    }

    /// The measure of the optimizer target and the YAML key that names it: `optimize`, or
    /// the legacy key `optimization_target`. `None` for no target.
    fn optimization_measure(&self) -> Option<(OptimizeMeasure, &'static str)> {
        if let Some(optimize) = &self.optimize {
            return optimize
                .minimize
                .or(optimize.maximize)
                .map(|measure| (measure, "optimize"));
        }
        let measure = match self.optimization_target {
            OptimizationTarget::None => return None,
            OptimizationTarget::MinimizeDistance => OptimizeMeasure::Gap,
            OptimizationTarget::MinimizeTtc | OptimizationTarget::MaximizeTtc => {
                OptimizeMeasure::Ttc
            }
            OptimizationTarget::MaximizeSeverity => OptimizeMeasure::RelativeSpeed,
            OptimizationTarget::MinimizePet => OptimizeMeasure::Pet,
        };
        Some((measure, "optimization_target"))
    }

    /// Check the `path:` key of each actor against the lane graph. The key must name a path
    /// of the road. On a straight road, a vehicle must start in a lane whose direction is the
    /// direction of the path, and a pedestrian must have `road_fwd`, the path that the
    /// pedestrian atoms read.
    fn check_actor_path_keys(
        &self,
        graph: &crate::road::LaneGraph,
        road: &RoadSpec,
    ) -> Result<(), String> {
        for actor in &self.actors {
            let Some(path) = &actor.path else {
                continue;
            };
            if graph.path(path).is_none() {
                let known: Vec<&str> = graph.paths().map(|p| p.id.as_str()).collect();
                return Err(format!(
                    "Actor {}: unknown path `{path}` on a `{}` road. The known paths are: {}",
                    actor.id,
                    road.form(),
                    known.join(", ")
                ));
            }
            let RoadSpec::Straight(straight) = road else {
                continue;
            };
            if actor.role == ActorRole::Pedestrian {
                if path != crate::road::STRAIGHT_FWD {
                    return Err(format!(
                        "Actor {}: a pedestrian crosses on the path `{}`, but `path` is `{path}`",
                        actor.id,
                        crate::road::STRAIGHT_FWD
                    ));
                }
                continue;
            }
            // A lane outside the road gets its own error in the loop over the actors.
            let Some(&lane_direction) = straight.lane_directions.get(actor.lane) else {
                continue;
            };
            let lane_path = if lane_direction == 1 {
                crate::road::STRAIGHT_FWD
            } else {
                crate::road::STRAIGHT_BWD
            };
            if path != lane_path {
                return Err(format!(
                    "Actor {}: the path `{path}` disagrees with lane {}, whose lane_directions \
                     entry is {lane_direction} and whose path is `{lane_path}`. Remove `path`, \
                     or move the actor to a lane in the direction of `{path}`",
                    actor.id, actor.lane
                ));
            }
        }
        Ok(())
    }

    /// Check the relation of the paths of each pair that the optimizer reads. `pet`
    /// needs a pair whose paths cross or merge. `gap`, `ttc` and `relative_speed` do not
    /// accept a pair whose paths cross or split: it has no shared frame. A pair with an actor that has no path is skipped;
    /// [`OptimizeSpec::validate`] reports an unknown actor.
    fn check_optimization_relations(
        &self,
        graph: &crate::road::LaneGraph,
        paths: &std::collections::BTreeMap<String, crate::road::PathId>,
    ) -> Result<(), String> {
        let Some((measure, key)) = self.optimization_measure() else {
            return Ok(());
        };
        for (a, b) in self.optimization_pairs() {
            let (Some(path_a), Some(path_b)) = (paths.get(&a), paths.get(&b)) else {
                continue;
            };
            let Some(relation) = graph.relation(path_a, path_b) else {
                continue;
            };
            let crossing = matches!(relation, crate::road::PairRelation::Crossing { .. });
            // A `Merge` pair has a PET on the overlap before the merge point.
            let merge = matches!(relation, crate::road::PairRelation::Merge { .. });
            if measure.needs_crossing() && !(crossing || merge) {
                return Err(format!(
                    "{key}: `pet` needs a pair whose paths cross or merge, but the paths \
                     `{path_a}` and `{path_b}` of `{a}` and `{b}` have the relation {}",
                    relation.kind()
                ));
            }
            if !measure.needs_crossing() && crossing {
                return Err(format!(
                    "{key}: `{}` needs a pair with a shared frame, but the paths `{path_a}` \
                     and `{path_b}` of `{a}` and `{b}` cross. Use `optimize: {{ minimize: \
                     pet, actors: [{a}, {b}] }}`",
                    measure.name()
                ));
            }
            // A `Split` pair has no pair frame yet: `ltl::pairs` rejects it later.
            if !measure.needs_crossing()
                && matches!(relation, crate::road::PairRelation::Split { .. })
            {
                return Err(format!(
                    "{key}: `{}` needs a pair with a shared frame, but the paths `{path_a}` \
                     and `{path_b}` of `{a}` and `{b}` split after a shared first lane and \
                     have no shared frame",
                    measure.name()
                ));
            }
        }
        Ok(())
    }

    /// Reject an actor whose lowest start position is past the end of its path. The solver
    /// bounds `s[horizon]` by the length of the path, thus such a start has no
    /// solution. The road length comes from the rules, so this runs after `rules.validate`.
    fn check_starts_within_paths(&self) -> Result<(), String> {
        let graph = crate::road::lane_graph(self).map_err(|e| format!("road: {e}"))?;
        let paths = self.scenario_type.get_model().actor_paths(self);
        for actor in self
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
        {
            let Some(path) = paths.get(&actor.id).and_then(|id| graph.path(id)) else {
                continue;
            };
            let (start, _) = crate::solver::encoder_utils::position_on_path(
                &graph,
                &path.id,
                actor.position.min(),
                actor.position.max(),
            );
            if start > path.length() {
                return Err(format!(
                    "actor {} starts at s = {start} m on the path `{}`, past its end at {} m. \
                     Move the start position, or make the road longer",
                    actor.id,
                    path.id,
                    path.length()
                ));
            }
        }
        Ok(())
    }

    /// Validate the specification
    pub fn validate(&self) -> Result<(), String> {
        // Ensure road specification is present
        if self.road.is_none() {
            return Err("road specification is required".to_string());
        }

        // Time parameters
        if self.time_step <= 0.0 {
            return Err("time_step must be positive".to_string());
        }
        if self.duration <= 0.0 {
            return Err("duration must be positive".to_string());
        }
        if self.duration < self.time_step {
            return Err("duration must be >= time_step".to_string());
        }
        // `time_step` was bounded below only by `> 0.0`, so
        // `time_step: 1e-9` with `duration: 10` gave `num_time_steps() = 10^10`
        // and the process hung building Z3 variables before it ever reached the
        // solver. The floor is the smallest step that yields a tractable
        // horizon; the ceiling on `duration` bounds the same product from the
        // other side.
        if self.time_step < MIN_TIME_STEP {
            return Err(format!(
                "time_step must be at least {MIN_TIME_STEP} s (got {}); smaller steps produce an intractable number of time steps",
                self.time_step
            ));
        }
        if self.duration > MAX_DURATION {
            return Err(format!(
                "duration must be at most {MAX_DURATION} s (got {})",
                self.duration
            ));
        }
        if self.num_time_steps() > MAX_TIME_STEPS {
            return Err(format!(
                "duration {} / time_step {} yields {} time steps, above the {MAX_TIME_STEPS} supported",
                self.duration,
                self.time_step,
                self.num_time_steps()
            ));
        }

        if let Some(pet) = &self.pet {
            if !self.scenario_type.has_conflict_zones() {
                return Err(format!(
                    "pet applies only to the scenario types crossing_conflict and \
                     merge_conflict, not to {}",
                    self.scenario_type
                ));
            }
            pet.validate(self.time_step)?;
        }

        if self.behavior.has_pass_key() && self.scenario_type != ScenarioType::Pass {
            return Err(format!(
                "behavior.passer, behavior.passed and behavior.oncoming apply only to the \
                 scenario type pass, not to {}",
                self.scenario_type
            ));
        }
        if self.behavior.has_crossing_key() && !self.scenario_type.has_conflict_zones() {
            return Err(format!(
                "behavior.first and behavior.second apply only to the scenario types \
                 crossing_conflict and merge_conflict, not to {}",
                self.scenario_type
            ));
        }

        // Safety constraints. A junction has neither key: the road check below reports it,
        // so that a scenario type with no path on a junction gives the error about the road.
        let on_junction = matches!(self.road, Some(RoadSpec::TJunction(_)));
        // `merge_conflict` takes both keys: the two actors share a frame after the merge point.
        let merge = self.scenario_type == ScenarioType::MergeConflict;
        for (key, value) in [
            ("min_ttc", self.min_ttc),
            ("min_distance", self.min_distance),
        ] {
            match value {
                Some(value) if (!on_junction || merge) && value <= 0.0 => {
                    return Err(format!("{key} must be positive"));
                }
                None if !on_junction => return Err(format!("missing field `{key}`")),
                _ => {}
            }
        }

        // A junction spec of another type has no `min_ttc` and no `min_distance`: the zone
        // formulas read `zone_order` and `pet`. A bulk string sets all keys, thus only a
        // mapping can misname.
        if on_junction && !merge {
            if let ConstraintModes::Detailed {
                min_ttc,
                min_distance,
                ..
            } = &self.constraint_modes
            {
                for (key, mode, replacement) in [
                    ("min_ttc", min_ttc, "pet"),
                    ("min_distance", min_distance, "zone_order"),
                ] {
                    if *mode != ConstraintMode::Enforce {
                        return Err(junction_mode_key_error(key, replacement));
                    }
                }
            }
        }

        // Validate road specification
        if let Some(road) = &self.road {
            road.validate()?;
            let graph = crate::road::lane_graph(self).map_err(|e| format!("road: {e}"))?;
            self.check_actor_path_keys(&graph, road)?;
            let paths = self.scenario_type.get_model().actor_paths(self);
            if let Some((id, path)) = paths.iter().find(|(_, path)| graph.path(path).is_none()) {
                // `check_actor_path_keys` accepted each `path:` key, thus the actor has no key
                // and got the default path of the straight road.
                let hint = match road {
                    RoadSpec::TJunction(_) => {
                        let known: Vec<&str> = graph.paths().map(|p| p.id.as_str()).collect();
                        format!(
                            ". Actor {id} has no `path`, and each actor on a `t_junction` road \
                             needs one. The known paths are: {}",
                            known.join(", ")
                        )
                    }
                    RoadSpec::Straight(_) => String::new(),
                };
                return Err(format!(
                    "scenario type `{}` does not accept a `{}` road: the road has no path \
                     `{path}`{hint}",
                    self.scenario_type,
                    road.form()
                ));
            }
            self.check_optimization_relations(&graph, &paths)?;
        }
        for (key, value) in [
            ("min_ttc", self.min_ttc),
            ("min_distance", self.min_distance),
        ] {
            if on_junction && !merge && value.is_some() {
                return Err(format!(
                    "a `t_junction` road takes no `{key}`: the paths of the actors cross and \
                     have no shared frame. Remove `{key}`; give the time margin of the pair as \
                     `pet`"
                ));
            }
        }

        // `lane_width` had a lower bound but no upper one, and the
        // three optional safety scalars below were never checked for sign at
        // all — a negative `min_lateral_distance` is a constraint no pair can
        // fail, silently disabling the check it looks like it enables.
        let lane_width = self.get_lane_width();
        if !(MIN_LANE_WIDTH..=MAX_LANE_WIDTH).contains(&lane_width) {
            return Err(format!(
                "lane_width must be within [{MIN_LANE_WIDTH}, {MAX_LANE_WIDTH}] m, got {lane_width}"
            ));
        }
        if let Some(v) = self.max_velocity {
            if v <= 0.0 {
                return Err(format!("max_velocity must be positive, got {v}"));
            }
        }
        if let Some(v) = self.min_velocity {
            if v < 0.0 {
                return Err(format!("min_velocity must be non-negative, got {v}"));
            }
        }
        if let (Some(lo), Some(hi)) = (self.min_velocity, self.max_velocity) {
            if lo > hi {
                return Err(format!("min_velocity {lo} exceeds max_velocity {hi}"));
            }
        }
        if let Some(d) = self.min_lateral_distance {
            if d <= 0.0 {
                return Err(format!("min_lateral_distance must be positive, got {d}"));
            }
        }
        if let Some(v) = self.max_relative_velocity {
            if v <= 0.0 {
                return Err(format!("max_relative_velocity must be positive, got {v}"));
            }
        }
        if self.max_lateral_acceleration <= 0.0 {
            return Err(format!(
                "max_lateral_acceleration must be positive, got {}",
                self.max_lateral_acceleration
            ));
        }

        self.rules.validate()?;
        self.check_starts_within_paths()?;

        // Generation parameters
        if self.num_scenarios == 0 {
            return Err("num_scenarios must be at least 1".to_string());
        }

        // NEW: Validate exactly one ego
        let ego_count = self
            .actors
            .iter()
            .filter(|a| a.role == ActorRole::Ego)
            .count();
        if ego_count != 1 {
            return Err(format!("Expected exactly 1 ego actor, found {}", ego_count));
        }

        // NEW: Validate at least one NPC or pedestrian
        let npc_count = self
            .actors
            .iter()
            .filter(|a| a.role == ActorRole::Npc || a.role == ActorRole::Pedestrian)
            .count();
        if npc_count == 0 {
            return Err("At least one NPC or pedestrian actor required".to_string());
        }

        // NEW: Validate unique actor IDs
        let mut seen_ids = std::collections::HashSet::new();
        for actor in &self.actors {
            if !seen_ids.insert(&actor.id) {
                return Err(format!("Duplicate actor ID: {}", actor.id));
            }
        }

        if let Some(optimize) = &self.optimize {
            if self.optimization_target != OptimizationTarget::None {
                return Err(
                    "set optimize or optimization_target, not both; optimize: { minimize: \
                     <measure>, actors: [a, b] } replaces optimization_target"
                        .to_string(),
                );
            }
            optimize.validate(&self.actors)?;
        }

        // NEW: Validate all actor parameters
        let num_lanes = self.get_num_lanes();
        for actor in &self.actors {
            if actor.initial_speed.min() < 0.0 {
                return Err(format!("{} initial_speed must be non-negative", actor.id));
            }
            if actor.acceleration.min() > actor.acceleration.max() {
                return Err(format!("{} acceleration range invalid", actor.id));
            }
            if let ValueOrRange::Range([min, max]) = actor.position {
                if min >= max {
                    return Err(format!("{} position range invalid: min >= max", actor.id));
                }
            }
            if let ValueOrRange::Range([min, max]) = actor.initial_speed {
                if min >= max {
                    return Err(format!(
                        "{} initial_speed range invalid: min >= max",
                        actor.id
                    ));
                }
            }
            // On a junction the `path` key gives the path of each actor. The path has one
            // lane across it, thus the actor has no lane index and no lane change. The YAML
            // reader rejects the keys `lane` and `position` on an actor with
            // `distance_to_zone`. Thus an actor without it has them. The fields are
            // public, so the values that the reader gives are also checked.
            if matches!(self.road, Some(RoadSpec::TJunction(_))) {
                if actor.distance_to_zone.is_none() || actor.lane != 0 {
                    return Err(junction_actor_key_error(&actor.id, "lane"));
                }
                if !actor.lane_changes.is_empty() {
                    return Err(format!(
                        "Actor {}: a `t_junction` road takes no `lane_changes`: the path of \
                         the actor has one lane across it",
                        actor.id
                    ));
                }
            } else if actor.distance_to_zone.is_some() {
                return Err(format!(
                    "Actor {}: `distance_to_zone` applies to a `t_junction` road only. Give \
                     `lane` and `position`",
                    actor.id
                ));
            }
            // Validate lane number
            if actor.lane >= num_lanes {
                return Err(format!(
                    "Actor {} lane {} exceeds num_lanes {}",
                    actor.id, actor.lane, num_lanes
                ));
            }
            if let Some(limits) = &actor.speed_limits {
                validate_speed_limits(actor, limits)?;
            }
            if let Some(size) = &actor.dimensions {
                validate_dimensions(&actor.id, size)?;
            }
            validate_actor_keys_for_role(actor)?;
            // Validate lane changes.
            //
            // All three of these used to be silent: an out-of-range
            // target clamped to the actor's current lane and the encoder then
            // encoded a "transition" from lane N to lane N; a `start_time`
            // past the horizon was dropped by `collect_lane_change_data`'s
            // `filter_map`; and a non-positive `duration` gave
            // `duration_steps = 0`, so `start_step >= end_step` and
            // `encode_smooth_lane_transition` returned early. In every case
            // the requested manoeuvre disappeared and the scenario was emitted
            // as if it had been performed.
            let horizon = self.num_time_steps();
            let mut current_lane = i64::try_from(actor.lane).unwrap_or(i64::MAX);
            let lane_frame = crate::solver::encoder_utils::actor_lateral_frame(self, &actor.id);
            let lane_count = i64::try_from(num_lanes).unwrap_or(i64::MAX);
            for lc in &actor.lane_changes {
                if lc.start_time < 0.0 {
                    return Err(format!(
                        "Actor {}: lane change start_time must be non-negative, got {}",
                        actor.id, lc.start_time
                    ));
                }
                if lc.duration <= 0.0 {
                    return Err(format!(
                        "Actor {}: lane change duration must be positive, got {} (a zero-length lane change is silently discarded by the encoder)",
                        actor.id, lc.duration
                    ));
                }
                if lc.duration < self.time_step {
                    return Err(format!(
                        "Actor {}: lane change duration {} is shorter than time_step {}, so it spans no time steps and would be discarded",
                        actor.id,
                        lc.duration, self.time_step
                    ));
                }
                // A change that starts at or past the horizon never happens.
                //
                // The bound is `>=`, not `>`. Step `horizon` is the
                // *last* state in the trajectory, so a change scheduled to
                // begin there spans no simulated step at all — the same
                // "requested manoeuvre disappeared" class this check exists
                // to reject, and exactly what `CartesianEncoder::
                // encode_smooth_lane_transition` discards with its own
                // `start_step >= self.horizon` guard. With `>` the two
                // disagreed on precisely one value, and a spec landing on it
                // reached the encoder with a lane change that was dropped
                // while the step it was scheduled for was left with no
                // lateral constraint at all: `lane` floated free of `py`
                // (`cut_in_right.yaml` truncated to `duration: 5.0` gave
                // py = 5.00, inside lane 1, with lane = 0 at t = 10).
                let start_step = time_to_steps(lc.start_time, self.time_step);
                if lane_change_start_past_horizon(start_step, horizon) {
                    return Err(format!(
                        "Actor {}: lane change starts at step {} (t = {:.3} s), at or past \
                         the scenario horizon of {} steps ({} s) — the last step is the \
                         final state, so the change would span no time step at all and \
                         be discarded",
                        actor.id,
                        start_step,
                        start_step as f64 * self.time_step,
                        horizon,
                        self.duration
                    ));
                }
                // A change that ends after the horizon would get a shorter duration.
                let end_step = start_step + time_to_steps(lc.duration, self.time_step);
                if end_step > horizon {
                    return Err(format!(
                        "Actor {}: lane change ends at step {} (t = {:.3} s), after the \
                         scenario horizon of {} steps ({} s); start_time + duration must not \
                         be more than the scenario duration",
                        actor.id,
                        end_step,
                        end_step as f64 * self.time_step,
                        horizon,
                        self.duration
                    ));
                }
                // Left is +1 lane on `road_fwd`, Right is -1; on `road_bwd` that is
                // mirrored in the road frame. Same rule as the encoders and
                // `EnterLeadModel::generate_ltl`.
                let delta = lane_frame.map_or(0, |frame| frame.lane_change_delta(lc.direction));
                let target = current_lane + delta;
                if target < 0 || target >= lane_count {
                    return Err(format!(
                        "Actor {}: lane change {:?} from lane {} leaves the road (target lane {}, road has {} lanes 0..{})",
                        actor.id,
                        lc.direction,
                        current_lane,
                        target,
                        num_lanes,
                        num_lanes - 1
                    ));
                }
                current_lane = target;
            }

            // `scenarios::cut_in_conflict` has no branch for a cut-in
            // whose NPC never reaches the ego's lane, so such a spec would
            // give a conflict that cannot exist, or leave the spec's
            // `enforce`d `min_ttc` / `min_distance` never evaluated for the
            // pair: no metric is ever computed, so the scenario is reported
            // as satisfying constraints that were never once tested. `current_lane` here is the same
            // accumulated-delta target that `EnterLeadModel::generate_ltl`
            // computes to find the NPC's merge target, so
            // this reuses that arithmetic instead of duplicating it.
            if self.scenario_type == ScenarioType::EnterLead
                && matches!(actor.role, ActorRole::Npc | ActorRole::Pedestrian)
                && !actor.lane_changes.is_empty()
            {
                if let Ok(ego) = self.ego() {
                    let ego_lane = i64::try_from(ego.lane).unwrap_or(i64::MAX);
                    if current_lane != ego_lane {
                        return Err(format!(
                            "{} names a cut-in, but actor {}'s lane change(s) end in \
                             lane {current_lane} while the ego is in lane {ego_lane} — \
                             the two never share a lane, so no conflict is ever \
                             asserted and min_ttc/min_distance are never evaluated for \
                             this pair even when `enforce`d. Either change {}'s \
                             lane_changes to end in lane {ego_lane} (to match the ego), \
                             or move the ego to lane {current_lane} (to match where {} \
                             actually ends up)",
                            self.scenario_type, actor.id, actor.id, actor.id
                        ));
                    }
                }
            }
        }

        // Validate acceleration ranges
        if let Some(max_accel) = self.max_acceleration {
            if max_accel <= 0.0 {
                return Err("max_acceleration must be positive".to_string());
            }
        }

        if let Some(max_decel) = self.max_deceleration {
            if max_decel >= 0.0 {
                return Err("max_deceleration must be negative".to_string());
            }
        }

        // A bad constraint_modes shorthand is now a compile-time-unrepresentable
        // state (ConstraintShorthand) enforced at parse time by
        // ConstraintModes's custom Deserialize, so there is nothing
        // left to validate here.

        // Warn if violating constraints
        if self.constraint_modes.min_ttc() == ConstraintMode::Violate
            || self.constraint_modes.min_distance() == ConstraintMode::Violate
        {
            tracing::warn!("Adversarial mode enabled - constraints will be violated");
        }

        // Validate bicycle configuration
        if self.coordinate_system == CoordinateSystem::Bicycle {
            // Validate scenario-level bicycle config if present
            if let Some(ref bicycle_config) = self.bicycle_config {
                bicycle_config.validate()?;
            }

            // Ensure all actors have bicycle params (either from actor or scenario defaults)
            for actor in &self.actors {
                if actor.role != ActorRole::Pedestrian {
                    let params = self.get_bicycle_params(actor);
                    if params.is_none() {
                        return Err(format!(
                            "Actor {} requires bicycle_params when coordinate_system is bicycle \
                             (either specify bicycle_params for the actor or bicycle_config at scenario level)",
                            actor.id
                        ));
                    }
                    // Validate actor-specific params if present
                    if let Some(ref params) = actor.bicycle_params {
                        params.validate()?;
                    }
                }
            }
            self.check_turn_radii()?;
        }

        // Validate bicycle params are only used with bicycle coordinate system
        if self.coordinate_system != CoordinateSystem::Bicycle {
            if self.bicycle_config.is_some() {
                return Err(
                    "bicycle_config can only be used with coordinate_system: bicycle".to_string(),
                );
            }
            for actor in &self.actors {
                if actor.bicycle_params.is_some() {
                    return Err(format!(
                        "Actor {} has bicycle_params but coordinate_system is not bicycle",
                        actor.id
                    ));
                }
            }
        }

        Ok(())
    }

    /// Reject an actor whose path has a curve that is tighter than its bicycle model can turn
    /// (F3).
    ///
    /// The kinematic bicycle model turns on a radius of `R_min = L / tan(δ_max)` or more
    /// ([`BicycleParams::min_turn_radius`]). The encoding bounds the steering relative to the
    /// path tangent, and the curvature of the path is not part of that bound. Thus a segment
    /// of the path with `|κ| · R_min > 1` gives an error. The parameters are the ones that the
    /// bicycle encoder uses ([`Self::get_bicycle_params`]). On a junction path the actor stays
    /// on the centre of the band, which is the reference line. Thus the radius of a curve is
    /// `1 / |κ|`. Call this after the bicycle parameters are validated, and only for a spec
    /// with `coordinate_system: bicycle`.
    fn check_turn_radii(&self) -> Result<(), String> {
        let graph = crate::road::lane_graph(self).map_err(|e| format!("road: {e}"))?;
        let paths = self.scenario_type.get_model().actor_paths(self);
        for actor in &self.actors {
            if actor.role == ActorRole::Pedestrian {
                continue;
            }
            let Some(params) = self.get_bicycle_params(actor) else {
                continue;
            };
            let Some(path) = paths.get(&actor.id).and_then(|id| graph.path(id)) else {
                continue;
            };
            let r_min = params.min_turn_radius();
            let curvature = path
                .curvature_profile()
                .iter()
                .map(|(_, kappa)| kappa.abs())
                .fold(0.0, f64::max);
            if curvature * r_min > 1.0 {
                return Err(format!(
                    "actor `{}` cannot drive path `{}`: the path has a curve of radius {:.2} m, \
                     but the bicycle model of the actor cannot turn on a radius less than \
                     {:.1} m (wheelbase {} m / tan(max_steering_angle {} rad)). Use a shorter \
                     wheelbase or a larger max_steering_angle",
                    actor.id,
                    path.id,
                    1.0 / curvature,
                    r_min,
                    params.wheelbase,
                    params.max_steering_angle,
                ));
            }
        }
        Ok(())
    }

    /// Get the number of time steps in the scenario
    pub fn num_time_steps(&self) -> usize {
        (self.duration / self.time_step).ceil() as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::cut_in_from_right_spec;

    /// The SVG and GIF exporters pick an actor's colour from this text, so it must stay
    /// the same word as the YAML `role:` value.
    #[test]
    fn test_actor_role_display_is_the_yaml_name() {
        for (role, name) in [
            (ActorRole::Ego, "ego"),
            (ActorRole::Npc, "npc"),
            (ActorRole::Pedestrian, "pedestrian"),
        ] {
            assert_eq!(role.to_string(), name);
        }
    }

    #[test]
    fn test_num_time_steps() {
        let spec = create_test_spec();
        assert_eq!(spec.num_time_steps(), 20); // 10.0 / 0.5 = 20
    }

    #[test]
    fn test_actor_spec_helpers() {
        let spec = create_test_spec();

        assert!(spec.ego().is_ok());
        assert_eq!(spec.ego().unwrap().id, "ego");
        assert_eq!(spec.npcs().len(), 1);
        assert_eq!(spec.npcs()[0].id, "npc");
        assert!(spec.get_actor("ego").is_some());
        assert!(spec.get_actor("npc").is_some());
        assert!(spec.get_actor("unknown").is_none());
    }

    fn create_valid_spec() -> ScenarioSpec {
        let spec = cut_in_from_right_spec();
        assert!(
            spec.validate().is_ok(),
            "fixture must be valid: {:?}",
            spec.validate()
        );
        spec
    }

    /// A lane change off the edge of the road is an error, not a clamp.
    ///
    /// `bicycle.rs` clamps the target with
    /// `(current_lane + lane_delta).clamp(0, num_lanes - 1)`, so `direction:
    /// right` from lane 0 on `road_fwd` used to become a "transition" from lane 0 to lane 0 —
    /// the requested manoeuvre silently disappeared and the scenario was
    /// emitted as though it had been performed.
    #[test]
    fn test_validate_rejects_lane_change_off_the_road() {
        let mut spec = create_valid_spec();
        spec.actors[1].lane = 0;
        spec.actors[1].lane_changes[0].direction = LaneChangeDirection::Right;

        let err = spec
            .validate()
            .expect_err("right from lane 0 on `road_fwd` leaves the road");
        assert!(
            err.contains("leaves the road") && err.contains("npc"),
            "error must name the actor and the problem, got: {err}"
        );
    }

    /// The actor key `speed_limits` parses in both shapes: one number `v` means
    /// `[v, v]`, and a pair is `[min, max]`. Each form is valid when it holds the
    /// `initial_speed` range of the actor.
    #[test]
    fn test_speed_limits_accepts_a_number_or_a_range() {
        // Drop any actor-level `speed_limits` line, so the rows below add the only one.
        let base: String = include_str!("../../examples/cut_in_left.yaml")
            .lines()
            .filter(|line| !line.starts_with("    speed_limits:"))
            .map(|line| format!("{line}\n"))
            .collect();
        let npc_speed = "    initial_speed: [16.0, 20.0]\n";
        let rows = [
            (
                "number",
                "    initial_speed: 18.0\n    speed_limits: 18.0\n",
                (18.0, 18.0),
            ),
            (
                "range",
                "    initial_speed: [16.0, 20.0]\n    speed_limits: [10.0, 25.0]\n",
                (10.0, 25.0),
            ),
        ];
        for (case, npc_lines, expected) in rows {
            let yaml = base.replacen(npc_speed, npc_lines, 1);
            assert_ne!(yaml, base, "{case}: the row must change the YAML");
            let spec = crate::dsl::parse_yaml(&yaml)
                .unwrap_or_else(|e| panic!("{case}: must parse and validate: {e}"));
            let npc = spec.get_actor("npc").expect("cut_in_left has an npc");
            let limits = npc
                .speed_limits
                .as_ref()
                .unwrap_or_else(|| panic!("{case}: the npc has no speed_limits"));
            assert_eq!((limits.min(), limits.max()), expected, "{case}");
            assert!(spec.ego().unwrap().speed_limits.is_none(), "{case}");
        }
    }

    /// A lane change scheduled past the horizon is an error.
    ///
    /// `encoder_utils::collect_lane_change_data` dropped these with a
    /// `filter_map` returning `None`, with no warning.
    #[test]
    fn test_validate_rejects_lane_change_past_the_horizon() {
        let mut spec = create_valid_spec();
        // duration 10.0, so the horizon is t = 10.0.
        spec.actors[1].lane_changes[0].start_time = 30.0;

        let err = spec
            .validate()
            .expect_err("a lane change at t = 30 in a 10 s scenario cannot happen");
        assert!(
            err.contains("past the") && err.contains("horizon"),
            "error must say the change is past the horizon, got: {err}"
        );
    }

    /// The boundary case the check above lets through.
    ///
    /// `start_step == horizon` schedules the change to begin at the *final*
    /// state of the trajectory, so it spans no simulated step — the same
    /// silently-discarded manoeuvre the check above rejects, and exactly what
    /// `CartesianEncoder::encode_smooth_lane_transition` discards with its own
    /// `start_step >= self.horizon` guard. The check said `>` and so disagreed
    /// with the encoder on precisely this one value.
    #[test]
    fn test_validate_rejects_lane_change_starting_at_the_last_step() {
        let mut spec = create_valid_spec();
        // horizon = duration / time_step steps; put the change on the last one.
        let horizon = spec.num_time_steps();
        spec.actors[1].lane_changes[0].start_time = horizon as f64 * spec.time_step;

        let err = spec
            .validate()
            .expect_err("a lane change beginning at the final state spans no time step");
        assert!(
            err.contains("past the") && err.contains("horizon"),
            "error must say the change is at or past the horizon, got: {err}"
        );
    }

    /// A non-positive lane-change duration is an error.
    ///
    /// `duration: 0` gave `duration_steps = 0`, so `start_step >= end_step`
    /// and `encode_smooth_lane_transition` returned early,
    /// again silently discarding the change. Only
    /// `min > max` was ever checked.
    #[test]
    fn test_validate_rejects_zero_lane_change_duration() {
        let mut spec = create_valid_spec();
        spec.actors[1].lane_changes[0].duration = 0.0;

        let err = spec
            .validate()
            .expect_err("a zero-length lane change is not a lane change");
        assert!(
            err.contains("duration must be positive"),
            "error must name the field and the accepted range, got: {err}"
        );
    }

    /// `time_step: 1e-9` is rejected instead of hanging.
    ///
    /// With `duration: 10` it gives `num_time_steps() = 10^10`, and the
    /// process died building Z3 variables long before it reached the solver.
    /// `validate` only ever checked `time_step > 0.0`.
    #[test]
    fn test_validate_rejects_a_time_step_that_would_hang() {
        let mut spec = create_valid_spec();
        spec.time_step = 1e-9;

        let err = spec
            .validate()
            .expect_err("1e-9 s steps over 10 s is 10^10 time steps");
        assert!(
            err.contains("time_step must be at least"),
            "error must name the field and the accepted range, got: {err}"
        );
    }

    /// Each error of the `optimize:` key, and of `optimization_target` on a pair that it
    /// cannot read, through the YAML parser. A row gives the base spec, the YAML lines added
    /// to it and the parts of the message. `examples/cut_in_left.yaml` has the actors `ego`
    /// and `npc` on a straight road (relation `Parallel`). `JUNCTION` has them on paths that
    /// cross (relation `Crossing`).
    #[test]
    fn test_optimize_rejects_each_invalid_target() {
        let straight = include_str!("../../examples/cut_in_left.yaml");
        const JUNCTION: &str = r#"
scenario_type: crossing_conflict
time_step: 0.25
duration: 7.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 1.0 }
behavior: { first: npc, second: ego }
actors:
  - { id: ego, role: ego, path: left_turn, distance_to_zone: 10.0, initial_speed: 4.0, acceleration: [-3.0, 2.0] }
  - { id: npc, role: npc, path: straight_sb, distance_to_zone: 10.0, initial_speed: 8.0, acceleration: [-3.0, 2.0] }
"#;
        // The two turns share the lane `stem_in` and then split (relation `Split`).
        let split = JUNCTION.replace("path: straight_sb", "path: right_turn");
        let rows: [(&str, &str, &str, &[&str]); 12] = [
            (
                "unknown measure",
                straight,
                "optimize: { minimize: speed, actors: [ego, npc] }",
                &["unknown variant `speed`"],
            ),
            (
                "unknown actor",
                straight,
                "optimize: { minimize: gap, actors: [ego, ghost] }",
                &["optimize.actors names `ghost`, which is not an actor of the spec"],
            ),
            (
                "direction not supported",
                straight,
                "optimize: { maximize: gap, actors: [ego, npc] }",
                &["optimize cannot maximize gap"],
            ),
            (
                "both keys",
                straight,
                "optimization_target: minimize_ttc\noptimize: { minimize: ttc, actors: [ego, npc] }",
                &["set optimize or optimization_target, not both"],
            ),
            (
                "no direction",
                straight,
                "optimize: { actors: [ego, npc] }",
                &["exactly one of minimize: and maximize:"],
            ),
            (
                "two directions",
                straight,
                "optimize: { minimize: gap, maximize: ttc, actors: [ego, npc] }",
                &["exactly one of minimize: and maximize:"],
            ),
            (
                "same actor twice",
                straight,
                "optimize: { minimize: gap, actors: [ego, ego] }",
                &["optimize.actors must name two different actors"],
            ),
            (
                "pet on a Parallel pair",
                straight,
                "optimize: { minimize: pet, actors: [ego, npc] }",
                &[
                    "optimize: `pet` needs a pair whose paths cross",
                    "of `ego` and `npc` have the relation Parallel",
                ],
            ),
            (
                "gap on a Crossing pair",
                JUNCTION,
                "optimize: { minimize: gap, actors: [ego, npc] }",
                &[
                    "optimize: `gap` needs a pair with a shared frame",
                    "of `ego` and `npc` cross",
                ],
            ),
            (
                "gap on a Split pair",
                &split,
                "optimize: { minimize: gap, actors: [ego, npc] }",
                &[
                    "optimize: `gap` needs a pair with a shared frame",
                    "of `ego` and `npc` split after a shared first lane",
                ],
            ),
            (
                "legacy key on a Crossing pair",
                JUNCTION,
                "optimization_target: minimize_ttc",
                &[
                    "optimization_target: `ttc` needs a pair with a shared frame",
                    "Use `optimize: { minimize: pet, actors: [ego, npc] }`",
                ],
            ),
            (
                "minimize_pet in the legacy key",
                straight,
                "optimization_target: minimize_pet",
                &["unknown variant `minimize_pet`"],
            ),
        ];
        for (name, base, lines, expected) in rows {
            let yaml = format!("{base}\n{lines}\n");
            let err = crate::dsl::parser::parse_yaml(&yaml)
                .expect_err(&format!("{name}: the spec must be rejected"))
                .to_string();
            for part in expected {
                assert!(
                    err.contains(part),
                    "{name}: the error must contain `{part}`, got: {err}"
                );
            }
        }
    }

    /// The optional safety scalars are checked for sign.
    ///
    /// A negative `min_lateral_distance` is a constraint no pair can fail, so
    /// it silently disables the check it looks like it enables.
    #[test]
    fn test_validate_rejects_negative_optional_bounds() {
        for (name, apply) in [
            (
                "min_lateral_distance",
                (|s: &mut ScenarioSpec| s.min_lateral_distance = Some(-1.0))
                    as fn(&mut ScenarioSpec),
            ),
            ("max_velocity", |s: &mut ScenarioSpec| {
                s.max_velocity = Some(-1.0)
            }),
            ("max_relative_velocity", |s: &mut ScenarioSpec| {
                s.max_relative_velocity = Some(-1.0)
            }),
        ] {
            let mut spec = create_valid_spec();
            apply(&mut spec);
            let err = spec
                .validate()
                .expect_err("negative bound must be rejected");
            assert!(err.contains(name), "error must name {name}, got: {err}");
        }
    }

    /// `lane_width` is bounded from above as well as below.
    #[test]
    fn test_validate_rejects_an_absurd_lane_width() {
        let mut spec = create_valid_spec();
        if let Some(RoadSpec::Straight(road)) = spec.road.as_mut() {
            road.lane_width = 500.0;
        }
        let err = spec.validate().expect_err("a 500 m lane is not a lane");
        assert!(
            err.contains("lane_width must be within"),
            "error must name the field and the accepted range, got: {err}"
        );
    }

    /// The top-level `lane_width` was removed. A file that still sets it
    /// gets an error that names the replacement, not a silent ignore. The same
    /// key inside an actor is an ordinary unknown field and keeps serde's error.
    #[test]
    fn test_top_level_lane_width_is_rejected_with_the_replacement() {
        let base = include_str!("../../examples/cut_in_left.yaml");
        let nested = base.replacen("    role: ego\n", "    role: ego\n    lane_width: 3.5\n", 1);
        assert_ne!(nested, base, "the nested row must change the YAML");
        let rows = [
            ("top level", format!("{base}\nlane_width: 3.5\n"), true),
            ("inside an actor", nested, false),
        ];
        for (case, yaml, wants_replacement) in rows {
            let err = crate::dsl::parse_yaml(&yaml)
                .expect_err("a lane_width key here must be rejected")
                .to_string();
            assert_eq!(
                err.contains("use road.lane_width"),
                wants_replacement,
                "{case}: {err}"
            );
            assert!(
                wants_replacement || err.contains("unknown field `lane_width`"),
                "{case}: {err}"
            );
        }
    }

    /// The actor key `speed` was renamed to `initial_speed`. A file that still
    /// sets `speed` in an actor gets an error that names the replacement. The same key in
    /// another mapping is an ordinary unknown field and keeps serde's error.
    #[test]
    fn test_actor_speed_is_rejected_with_the_replacement() {
        let base = include_str!("../../examples/cut_in_left.yaml");
        let in_actor = base.replacen(
            "    initial_speed: [14.0, 16.0]\n",
            "    speed: [14.0, 16.0]\n",
            1,
        );
        let in_road = base.replacen("  num_lanes: 3\n", "  num_lanes: 3\n  speed: 10.0\n", 1);
        assert_ne!(in_actor, base, "the actor row must change the YAML");
        assert_ne!(in_road, base, "the road row must change the YAML");
        let rows = [
            ("inside an actor", in_actor, true),
            ("inside the road", in_road, false),
        ];
        for (case, yaml, wants_replacement) in rows {
            let err = crate::dsl::parse_yaml(&yaml)
                .expect_err("a speed key here must be rejected")
                .to_string();
            assert_eq!(
                err.contains("use initial_speed"),
                wants_replacement,
                "{case}: {err}"
            );
            assert!(
                wants_replacement || err.contains("unknown field `speed`"),
                "{case}: {err}"
            );
        }
    }

    /// The actor key `direction` was removed: the path of the actor gives the
    /// direction of travel. A file that still sets `direction` in an actor gets an error that
    /// names `path`. The same key in another mapping is an ordinary unknown field and keeps
    /// serde's error.
    #[test]
    fn test_actor_direction_is_rejected_with_the_replacement() {
        let base = include_str!("../../examples/cut_in_left.yaml");
        let in_actor = base.replacen(
            "    initial_speed: [14.0, 16.0]\n",
            "    initial_speed: [14.0, 16.0]\n    direction: 1\n",
            1,
        );
        let in_road = base.replacen("  num_lanes: 3\n", "  num_lanes: 3\n  direction: 1\n", 1);
        assert_ne!(in_actor, base, "the actor row must change the YAML");
        assert_ne!(in_road, base, "the road row must change the YAML");
        let rows = [
            ("inside an actor", in_actor, true),
            ("inside the road", in_road, false),
        ];
        for (case, yaml, wants_replacement) in rows {
            let err = crate::dsl::parse_yaml(&yaml)
                .expect_err("a direction key here must be rejected")
                .to_string();
            assert_eq!(
                err.contains("remove `direction`, or set `path:`"),
                wants_replacement,
                "{case}: {err}"
            );
            assert!(
                wants_replacement || err.contains("unknown field `direction`"),
                "{case}: {err}"
            );
        }
    }

    /// A `behavior` key or value that `ActorBehavior` does not know is a YAML error that names
    /// it. The removed key `speed_retention` gives an error that names its replacement
    /// `speed_limits`. The role check of a known key is in `tests/api_error_paths_test.rs`.
    #[test]
    fn test_actor_behavior_rejects_an_unknown_key_or_value() {
        let base = include_str!("../../examples/pedestrian_crossing.yaml");
        let walk = "      walking_mode: walk ";
        let rows = [
            ("misspelt key", "      walking_moad: walk ", "walking_moad"),
            ("unknown walking mode", "      walking_mode: fly ", "fly"),
            ("removed key", "      speed_retention: 0.5 ", "speed_limits"),
        ];
        for (case, line, needle) in rows {
            let yaml = base.replacen(walk, line, 1);
            assert_ne!(yaml, base, "{case}: the row must change the YAML");
            let err = crate::dsl::parse_yaml(&yaml).expect_err(case);
            let msg = err.to_string();
            assert!(
                matches!(err, crate::error::ScenarioGenError::YamlParse(_)),
                "{case}: expected a YAML error, got: {msg}"
            );
            assert!(msg.contains(needle), "{case}: {msg:?} lacks {needle:?}");
        }
    }

    /// A `path:` key that agrees with the start lane is accepted, on a forward and on
    /// a backward lane. The rejection rows are in
    /// `test_validate_rejects_each_broken_spec_with_its_own_message`.
    #[test]
    fn test_validate_accepts_a_path_that_agrees_with_the_start_lane() {
        let mut spec = create_valid_spec();
        spec.road = Some(RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, -1],
            road_length: None,
        }));
        spec.actors[0].lane = 0;
        spec.actors[0].path = Some("road_fwd".to_string());
        spec.actors[1].lane = 1;
        spec.actors[1].lane_changes.clear();
        spec.actors[1].path = Some("road_bwd".to_string());
        spec.validate()
            .expect("a path in the direction of the start lane is valid");
    }

    /// Make `s` a valid `crossing_conflict` spec on a `t_junction` road: no `min_ttc` and no
    /// `min_distance`, the roles `first: npc` and `second: ego`, and for each actor lane 0, no
    /// lane change, a `distance_to_zone` and a path (`ego` on `left_turn`, `npc` on
    /// `straight_sb`).
    fn on_junction(s: &mut ScenarioSpec) {
        s.scenario_type = ScenarioType::CrossingConflict;
        s.behavior.first = Some("npc".to_string());
        s.behavior.second = Some("ego".to_string());
        s.road = Some(RoadSpec::TJunction(TJunctionSpec {
            lane_width: 3.5,
            corner: 2.0,
            arm_length: 50.0,
        }));
        s.min_ttc = None;
        s.min_distance = None;
        for actor in &mut s.actors {
            actor.lane = 0;
            actor.distance_to_zone = Some(ValueOrRange::Value(10.0));
            actor.lane_changes.clear();
            let path = if actor.id == "ego" {
                "left_turn"
            } else {
                "straight_sb"
            };
            actor.path = Some(path.to_string());
        }
    }

    /// A `ScenarioSpec` mutation and the message substring `validate()` must
    /// answer it with.
    type SpecRow = (&'static str, fn(&mut ScenarioSpec), &'static str);

    /// Every rejection branch of `ScenarioSpec::validate` that has no test of
    /// its own above. Each row starts from `create_valid_spec()`, breaks one
    /// thing and names the substring of the message the user sees. The
    /// substring names the check, so a reorder of the checks that lets another
    /// check reject the spec first fails the row.
    #[test]
    fn test_validate_rejects_each_broken_spec_with_its_own_message() {
        let rows: &[SpecRow] = &[
            (
                "no road",
                |s| s.road = None,
                "road specification is required",
            ),
            (
                "zero t_junction corner",
                |s| {
                    s.road = Some(RoadSpec::TJunction(TJunctionSpec {
                        lane_width: 3.5,
                        corner: 0.0,
                        arm_length: 50.0,
                    }))
                },
                "road.t_junction.corner must be finite and positive, got 0",
            ),
            (
                "enter_lead on a t_junction road",
                |s| {
                    s.road = Some(RoadSpec::TJunction(TJunctionSpec {
                        lane_width: 3.5,
                        corner: 2.0,
                        arm_length: 50.0,
                    }))
                },
                "scenario type `enter_lead` does not accept a `t_junction` road",
            ),
            (
                "lane 1 on a junction actor",
                |s| {
                    on_junction(s);
                    s.actors[0].lane = 1;
                },
                "Actor ego: a `t_junction` road takes no `lane`",
            ),
            (
                "no path on a junction actor",
                |s| {
                    on_junction(s);
                    s.actors[1].path = None;
                },
                "the road has no path `road_fwd`. Actor npc has no `path`, and each actor on a \
                 `t_junction` road needs one. The known paths are: left_turn, north_right, \
                 right_turn, south_left, straight_nb, straight_sb",
            ),
            (
                "a lane change on a junction actor",
                |s| {
                    let lane_changes = s.actors[1].lane_changes.clone();
                    on_junction(s);
                    s.actors[1].lane_changes = lane_changes;
                },
                "Actor npc: a `t_junction` road takes no `lane_changes`",
            ),
            (
                "pet on enter_lead",
                |s| {
                    s.pet = Some(PetSpec {
                        min: 1.0,
                        max: None,
                    })
                },
                "pet applies only to the scenario types crossing_conflict and merge_conflict, \
                 not to enter_lead",
            ),
            (
                "behavior.passer on enter_lead",
                |s| s.behavior.passer = Some("npc".to_string()),
                "behavior.passer, behavior.passed and behavior.oncoming apply only to the \
                 scenario type pass, not to enter_lead",
            ),
            (
                "behavior.passer on crossing_conflict",
                |s| {
                    on_junction(s);
                    s.behavior.passer = Some("npc".to_string());
                },
                "behavior.passer, behavior.passed and behavior.oncoming apply only to the \
                 scenario type pass, not to crossing_conflict",
            ),
            (
                "behavior.first on pass",
                |s| {
                    s.scenario_type = ScenarioType::Pass;
                    s.behavior.first = Some("npc".to_string());
                },
                "behavior.first and behavior.second apply only to the scenario types \
                 crossing_conflict and merge_conflict, not to pass",
            ),
            (
                "behavior.second on enter_lead",
                |s| s.behavior.second = Some("ego".to_string()),
                "behavior.first and behavior.second apply only to the scenario types \
                 crossing_conflict and merge_conflict, not to enter_lead",
            ),
            (
                "behavior.oncoming on enter_lead",
                |s| s.behavior.oncoming = Some("npc".to_string()),
                "behavior.passer, behavior.passed and behavior.oncoming apply only to the \
                 scenario type pass, not to enter_lead",
            ),
            (
                "pet.max with fewer whole steps than pet.min",
                |s| {
                    on_junction(s);
                    // 0.5 s steps: min 1.1 s is 3 steps, max 1.4 s is 2 steps.
                    s.pet = Some(PetSpec {
                        min: 1.1,
                        max: Some(1.4),
                    });
                },
                "pet.max 1.4 gives 2 whole time steps of 0.5 s, fewer than the 3 steps",
            ),
            (
                "zero time_step",
                |s| s.time_step = 0.0,
                "time_step must be positive",
            ),
            (
                "zero duration",
                |s| s.duration = 0.0,
                "duration must be positive",
            ),
            (
                "duration below time_step",
                |s| s.duration = 0.25,
                "duration must be >= time_step",
            ),
            (
                "duration above the cap",
                |s| s.duration = MAX_DURATION + 1.0,
                "duration must be at most",
            ),
            (
                "too many time steps",
                |s| {
                    s.duration = MAX_DURATION;
                    s.time_step = 0.01;
                },
                "time steps, above the 100000 supported",
            ),
            (
                "zero min_ttc",
                |s| s.min_ttc = Some(0.0),
                "min_ttc must be positive",
            ),
            (
                "zero min_distance",
                |s| s.min_distance = Some(0.0),
                "min_distance must be positive",
            ),
            (
                "negative min_velocity",
                |s| s.min_velocity = Some(-1.0),
                "min_velocity must be non-negative",
            ),
            (
                "min_velocity above max_velocity",
                |s| {
                    s.min_velocity = Some(20.0);
                    s.max_velocity = Some(10.0);
                },
                "min_velocity 20 exceeds max_velocity 10",
            ),
            (
                "zero max_lateral_acceleration",
                |s| s.max_lateral_acceleration = 0.0,
                "max_lateral_acceleration must be positive",
            ),
            (
                "forward_progress_fraction above 1",
                |s| s.rules.forward_progress_fraction = 1.5,
                "rules.forward_progress_fraction must be within [0, 1], got 1.5",
            ),
            (
                "negative terminal_speed_fraction",
                |s| s.rules.terminal_speed_fraction = -0.1,
                "rules.terminal_speed_fraction must be within [0, 1], got -0.1",
            ),
            (
                "lateral_velocity_ratio above the small-heading bound",
                |s| s.rules.lateral_velocity_ratio = 0.5,
                "rules.lateral_velocity_ratio must be above 0 and at most 0.3",
            ),
            (
                "max_lateral_speed above 5 m/s",
                |s| s.rules.max_lateral_speed = 6.0,
                "rules.max_lateral_speed must be above 0 and at most 5 m/s, got 6",
            ),
            (
                "walk speed above run speed",
                |s| s.rules.pedestrian_walk_speed = 6.0,
                "rules.pedestrian_walk_speed must be above 0 and at most pedestrian_run_speed",
            ),
            (
                "pedestrian_run_speed above 12 m/s",
                |s| s.rules.pedestrian_run_speed = 13.0,
                "rules.pedestrian_run_speed must be above 0 and at most 12 m/s, got 13",
            ),
            (
                "zero pedestrian_acceleration",
                |s| s.rules.pedestrian_acceleration = 0.0,
                "rules.pedestrian_acceleration must be above 0 and at most 5 m/s²",
            ),
            (
                "lateral pedestrian box divisor below 1",
                |s| s.rules.pedestrian_box_divisors = [2.0, 0.5],
                "rules.pedestrian_box_divisors (lateral) must be within [1, 10], got 0.5",
            ),
            (
                "zero road_length_per_second",
                |s| s.rules.road_length_per_second = 0.0,
                "rules.road_length_per_second must be above 0 and at most 100 m/s",
            ),
            (
                "sidewalk_width above 10 m",
                |s| s.rules.sidewalk_width = 11.0,
                "rules.sidewalk_width must be above 0 and at most 10 m, got 11",
            ),
            (
                "empty ttc_levels",
                |s| s.rules.ttc_levels = vec![],
                "rules.ttc_levels must not be empty",
            ),
            (
                "zero first ttc level",
                |s| s.rules.ttc_levels = vec![0.0, 1.0],
                "rules.ttc_levels must be positive and strictly increasing, got [0.0, 1.0]",
            ),
            (
                "repeated ttc level",
                |s| s.rules.ttc_levels = vec![1.0, 2.0, 2.0],
                "rules.ttc_levels must be positive and strictly increasing, got [1.0, 2.0, 2.0]",
            ),
            (
                "falling ttc levels",
                |s| s.rules.ttc_levels = vec![2.0, 1.0],
                "rules.ttc_levels must be positive and strictly increasing, got [2.0, 1.0]",
            ),
            (
                "zero bicycle_speed_bucket_width",
                |s| s.rules.bicycle_speed_bucket_width = 0.0,
                "rules.bicycle_speed_bucket_width must be above 0 and at most 50 m/s, got 0",
            ),
            (
                "zero bicycle_max_speed_buckets",
                |s| s.rules.bicycle_max_speed_buckets = 0,
                "rules.bicycle_max_speed_buckets must be within [1, 64], got 0",
            ),
            (
                "zero curve_lateral_acceleration",
                |s| s.rules.curve_lateral_acceleration = 0.0,
                "rules.curve_lateral_acceleration must be above 0 and at most 10 m/s², got 0",
            ),
            (
                "curve_lateral_acceleration above 10 m/s²",
                |s| s.rules.curve_lateral_acceleration = 11.0,
                "rules.curve_lateral_acceleration must be above 0 and at most 10 m/s², got 11",
            ),
            (
                "zero num_scenarios",
                |s| s.num_scenarios = 0,
                "num_scenarios must be at least 1",
            ),
            (
                "no ego",
                |s| s.actors[0].role = ActorRole::Npc,
                "Expected exactly 1 ego actor, found 0",
            ),
            (
                "two egos",
                |s| s.actors[1].role = ActorRole::Ego,
                "Expected exactly 1 ego actor, found 2",
            ),
            (
                "no npc",
                |s| {
                    s.actors.truncate(1);
                },
                "At least one NPC or pedestrian actor required",
            ),
            (
                "duplicate actor id",
                |s| s.actors[1].id = "ego".to_string(),
                "Duplicate actor ID: ego",
            ),
            (
                "negative speed",
                |s| s.actors[1].initial_speed = ValueOrRange::Value(-1.0),
                "npc initial_speed must be non-negative",
            ),
            (
                "inverted acceleration range",
                |s| s.actors[1].acceleration = ValueOrRange::Range([3.0, -8.0]),
                "npc acceleration range invalid",
            ),
            (
                "inverted position range",
                |s| s.actors[1].position = ValueOrRange::Range([80.0, 60.0]),
                "npc position range invalid",
            ),
            (
                "inverted speed range",
                |s| s.actors[1].initial_speed = ValueOrRange::Range([14.0, 12.0]),
                "npc initial_speed range invalid",
            ),
            (
                "lane past the road",
                |s| s.actors[1].lane = 5,
                "lane 5 exceeds num_lanes 2",
            ),
            (
                "start past the end of a forward path",
                |s| {
                    s.road = Some(RoadSpec::Straight(StraightRoadSpec {
                        num_lanes: 2,
                        lane_width: 3.5,
                        lane_directions: vec![1, 1],
                        road_length: Some(100.0),
                    }));
                    s.actors[1].position = ValueOrRange::Range([120.0, 130.0]);
                },
                "actor npc starts at s = 120 m on the path `road_fwd`, past its end at 100 m",
            ),
            (
                "start past the end of a backward path",
                |s| {
                    s.road = Some(RoadSpec::Straight(StraightRoadSpec {
                        num_lanes: 2,
                        lane_width: 3.5,
                        lane_directions: vec![1, -1],
                        road_length: Some(100.0),
                    }));
                    s.actors[1].lane = 1;
                    s.actors[1].lane_changes.clear();
                    s.actors[1].position = ValueOrRange::Value(-5.0);
                },
                "actor npc starts at s = 105 m on the path `road_bwd`, past its end at 100 m",
            ),
            (
                "path against the start lane",
                |s| s.actors[1].path = Some("road_bwd".to_string()),
                "Actor npc: the path `road_bwd` disagrees with lane 0, whose lane_directions \
                 entry is 1 and whose path is `road_fwd`",
            ),
            (
                "unknown path id",
                |s| s.actors[1].path = Some("road_sideways".to_string()),
                "Actor npc: unknown path `road_sideways` on a `straight` road. The known \
                 paths are: road_bwd, road_fwd",
            ),
            (
                "speed_limits on a pedestrian",
                |s| {
                    s.actors[1].role = ActorRole::Pedestrian;
                    s.actors[1].speed_limits = Some(ValueOrRange::Range([10.0, 15.0]));
                },
                "Actor npc: speed_limits is not supported for pedestrians",
            ),
            (
                "speed_limits below zero",
                |s| s.actors[1].speed_limits = Some(ValueOrRange::Range([-1.0, 15.0])),
                "Actor npc: speed_limits must be finite with 0 <= min <= max, got [-1, 15]",
            ),
            (
                "inverted speed_limits",
                |s| s.actors[1].speed_limits = Some(ValueOrRange::Range([15.0, 10.0])),
                "Actor npc: speed_limits must be finite with 0 <= min <= max, got [15, 10]",
            ),
            (
                "speed_limits not finite",
                |s| s.actors[1].speed_limits = Some(ValueOrRange::Range([10.0, f64::INFINITY])),
                "Actor npc: speed_limits must be finite with 0 <= min <= max, got [10, inf]",
            ),
            (
                "speed_limits number without the initial_speed range",
                |s| s.actors[1].speed_limits = Some(ValueOrRange::Value(13.0)),
                "Actor npc: initial_speed [12, 14] must be inside speed_limits [13, 13]",
            ),
            (
                "speed_limits range without the initial_speed range",
                |s| s.actors[1].speed_limits = Some(ValueOrRange::Range([12.5, 20.0])),
                "Actor npc: initial_speed [12, 14] must be inside speed_limits [12.5, 20]",
            ),
            (
                // The cut-in of `cut_in_from_right_spec` starts at 5 s; the scenario lasts 10 s.
                "lane change that ends after the horizon",
                |s| s.actors[1].lane_changes[0].duration = 6.0,
                "Actor npc: lane change ends at step 22 (t = 11.000 s), after the scenario horizon of 20 steps",
            ),
            (
                "negative lane change start_time",
                |s| s.actors[1].lane_changes[0].start_time = -1.0,
                "lane change start_time must be non-negative",
            ),
            (
                "lane change shorter than time_step",
                |s| s.actors[1].lane_changes[0].duration = 0.25,
                "is shorter than time_step",
            ),
            (
                "cut-in that never reaches the ego lane",
                |s| s.actors[0].lane = 0,
                "never share a lane",
            ),
            (
                "zero actor length",
                |s| {
                    s.actors[1].dimensions = Some(ActorDimensions {
                        length: 0.0,
                        ..ActorDimensions::VEHICLE
                    })
                },
                "Actor npc: dimensions.length must be finite and positive, got 0",
            ),
            (
                "negative actor width",
                |s| {
                    s.actors[1].dimensions = Some(ActorDimensions {
                        width: -1.8,
                        ..ActorDimensions::VEHICLE
                    })
                },
                "Actor npc: dimensions.width must be finite and positive, got -1.8",
            ),
            (
                "infinite actor height",
                |s| {
                    s.actors[1].dimensions = Some(ActorDimensions {
                        height: f64::INFINITY,
                        ..ActorDimensions::VEHICLE
                    })
                },
                "Actor npc: dimensions.height must be finite and positive, got inf",
            ),
            (
                "zero max_acceleration",
                |s| s.max_acceleration = Some(0.0),
                "max_acceleration must be positive",
            ),
            (
                "zero max_deceleration",
                |s| s.max_deceleration = Some(0.0),
                "max_deceleration must be negative",
            ),
            (
                "bicycle system without any bicycle_params",
                |s| s.coordinate_system = CoordinateSystem::Bicycle,
                "Actor ego requires bicycle_params when coordinate_system is bicycle",
            ),
            (
                "bicycle_config without the bicycle system",
                |s| s.bicycle_config = Some(valid_bicycle_config()),
                "bicycle_config can only be used with coordinate_system: bicycle",
            ),
            (
                "bicycle_params without the bicycle system",
                |s| s.actors[1].bicycle_params = Some(valid_bicycle_params()),
                "Actor npc has bicycle_params but coordinate_system is not bicycle",
            ),
            (
                "invalid bicycle_config under the bicycle system",
                |s| {
                    s.coordinate_system = CoordinateSystem::Bicycle;
                    s.bicycle_config = Some(BicycleConfig {
                        default_wheelbase: 0.0,
                        ..valid_bicycle_config()
                    });
                },
                "default_wheelbase must be positive",
            ),
            (
                "invalid actor bicycle_params under the bicycle system",
                |s| {
                    s.coordinate_system = CoordinateSystem::Bicycle;
                    s.bicycle_config = Some(valid_bicycle_config());
                    s.actors[1].bicycle_params = Some(BicycleParams {
                        wheelbase: 0.0,
                        ..valid_bicycle_params()
                    });
                },
                "wheelbase must be positive",
            ),
        ];

        for (name, apply, expected) in rows {
            let mut spec = create_valid_spec();
            apply(&mut spec);
            let err = spec
                .validate()
                .expect_err(&format!("row '{name}' must be rejected"));
            assert!(
                err.contains(expected),
                "row '{name}': expected a message containing {expected:?}, got: {err}"
            );
        }
    }

    fn valid_bicycle_params() -> BicycleParams {
        BicycleParams {
            wheelbase: 2.7,
            max_steering_angle: 0.6,
            max_steering_rate: 0.5,
        }
    }

    fn valid_bicycle_config() -> BicycleConfig {
        BicycleConfig {
            default_wheelbase: 2.7,
            default_max_steering_angle: 0.6,
            default_max_steering_rate: 0.5,
        }
    }

    /// `RoadSpec::validate`: each rejection names its own check.
    #[test]
    fn test_road_spec_rejects_each_broken_road_with_its_own_message() {
        let rows: &[(&str, fn(&mut StraightRoadSpec), &str)] = &[
            (
                "lane_directions shorter than num_lanes",
                |r| r.lane_directions = vec![1, 1, -1],
                "lane_directions length (3) must equal num_lanes (4)",
            ),
            (
                "lane direction 2",
                |r| r.lane_directions = vec![1, 2, -1, -1],
                "lane_directions[1] = 2 must be +1 or -1",
            ),
            // [1,-1,1,-1] would place scenario lane 1 (y centre 5.25) at xodr's
            // left lane +1 (y in [7.0, 10.5]), a full lane-width off.
            (
                "interleaved directions",
                |r| r.lane_directions = vec![1, -1, 1, -1],
                "forward-then-backward",
            ),
            // Backward-first also breaks the exporter's right=forward,
            // left=backward split (see the comment on `RoadSpec::validate`).
            (
                "backward lanes first",
                |r| r.lane_directions = vec![-1, -1, 1, 1],
                "forward-then-backward",
            ),
            (
                "no lanes",
                |r| {
                    r.num_lanes = 0;
                    r.lane_directions = vec![];
                },
                "num_lanes must be at least 1",
            ),
            (
                "zero lane_width",
                |r| r.lane_width = 0.0,
                "lane_width must be positive",
            ),
            (
                "negative road_length",
                |r| r.road_length = Some(-1.0),
                "road_length must be positive",
            ),
        ];

        for (name, apply, expected) in rows {
            let mut road = StraightRoadSpec {
                num_lanes: 4,
                lane_width: 3.5,
                lane_directions: vec![1, 1, -1, -1],
                road_length: None,
            };
            road.validate().expect("the base road is valid");
            apply(&mut road);
            let err = road
                .validate()
                .expect_err(&format!("row '{name}' must be rejected"));
            assert!(
                err.contains(expected),
                "row '{name}': expected a message containing {expected:?}, got: {err}"
            );
        }
    }

    /// `BicycleParams::validate` and `BicycleConfig::validate` share their
    /// four checks and differ only in the `default_` prefix of the field name.
    /// `tan` is singular at pi/2, so the steering lock has to stay below it.
    #[test]
    fn test_bicycle_validate_rejects_each_broken_field_with_its_own_message() {
        let right_angle = std::f64::consts::FRAC_PI_2;
        // (wheelbase, max_steering_angle, max_steering_rate, message core)
        let rows: &[(f64, f64, f64, &str)] = &[
            (0.0, 0.6, 0.5, "wheelbase must be positive"),
            (2.7, 0.0, 0.5, "max_steering_angle must be positive"),
            (
                2.7,
                right_angle,
                0.5,
                "max_steering_angle must be below pi/2",
            ),
            (2.7, 2.0, 0.5, "max_steering_angle must be below pi/2"),
            (2.7, 0.6, 0.0, "max_steering_rate must be positive"),
        ];

        for &(wheelbase, angle, rate, core) in rows {
            let params = BicycleParams {
                wheelbase,
                max_steering_angle: angle,
                max_steering_rate: rate,
            };
            let err = params.validate().expect_err(core);
            assert!(err.contains(core), "params: expected {core:?}, got: {err}");

            let config = BicycleConfig {
                default_wheelbase: wheelbase,
                default_max_steering_angle: angle,
                default_max_steering_rate: rate,
            };
            let err = config.validate().expect_err(core);
            let prefixed = format!("default_{core}");
            assert!(
                err.contains(&prefixed),
                "config: expected {prefixed:?}, got: {err}"
            );
        }
    }

    /// A `ValueOrRange` is a number or a two-element `[min, max]` array.
    /// Every other array length is a parse error that names the expected
    /// shape.
    #[test]
    fn test_value_or_range_deserializes_a_number_or_a_pair_only() {
        let accepted: &[(&str, f64, f64, bool)] = &[
            ("5", 5.0, 5.0, true),
            ("2.5", 2.5, 2.5, true),
            ("[5.0, 15.0]", 5.0, 15.0, false),
        ];
        for &(yaml, min, max, fixed) in accepted {
            let v: ValueOrRange =
                serde_saphyr::from_str(yaml).unwrap_or_else(|e| panic!("{yaml:?} must parse: {e}"));
            assert_eq!(
                (v.min(), v.max(), v.is_fixed()),
                (min, max, fixed),
                "{yaml:?}"
            );
        }

        for (yaml, length) in [("[]", 0), ("[1.0]", 1), ("[1.0, 2.0, 3.0]", 3)] {
            let err = serde_saphyr::from_str::<ValueOrRange>(yaml)
                .expect_err(yaml)
                .to_string();
            assert!(
                err.contains(&format!("invalid length {length}"))
                    && err.contains("two-element [min, max] array"),
                "{yaml:?}: got: {err}"
            );
        }
    }

    fn create_test_spec() -> ScenarioSpec {
        ScenarioSpec {
            road: None,
            ..cut_in_from_right_spec()
        }
    }

    #[test]
    fn test_road_spec_accepts_forward_then_backward_block() {
        let ok = StraightRoadSpec {
            num_lanes: 4,
            lane_width: 3.5,
            lane_directions: vec![1, 1, -1, -1],
            road_length: None,
        };
        assert!(ok.validate().is_ok());

        let all_forward = StraightRoadSpec {
            num_lanes: 3,
            lane_width: 3.5,
            lane_directions: vec![1, 1, 1],
            road_length: None,
        };
        assert!(all_forward.validate().is_ok());

        let all_backward = StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![-1, -1],
            road_length: None,
        };
        assert!(all_backward.validate().is_ok());
    }

    #[test]
    fn test_get_lane_direction() {
        let road = StraightRoadSpec {
            num_lanes: 4,
            lane_width: 3.5,
            lane_directions: vec![1, 1, -1, -1],
            road_length: None,
        };

        assert_eq!(road.get_lane_direction(0), 1);
        assert_eq!(road.get_lane_direction(2), -1);
        assert_eq!(road.get_lane_direction(10), 1); // Out of bounds, default
    }

    #[test]
    fn test_scenario_spec_backward_compat() {
        let yaml = r#"
    scenario_type: enter_lead
    time_step: 0.5
    duration: 10.0
    actors:
      - id: ego
        role: ego
        lane: 0
        position: 50.0
        initial_speed: 15.0
        acceleration: [-8.0, 3.0]
      - id: npc
        role: npc
        lane: 1
        position: 60.0
        initial_speed: 13.0
        acceleration: [-8.0, 3.0]
    min_ttc: 3.0
    min_distance: 5.0
    num_scenarios: 1
"#;

        let spec: ScenarioSpec = serde_saphyr::from_str(yaml).unwrap();
        assert_eq!(spec.get_lane_width(), 3.5);
        assert_eq!(spec.get_num_lanes(), 2); // Default
        assert_eq!(spec.get_lane_direction(0), 1); // All forward
    }

    #[test]
    fn test_parse_road_with_directions() {
        let yaml = r#"
scenario_type: enter_lead
time_step: 0.5
duration: 10.0
road:
  num_lanes: 4
  lane_width: 3.5
  lane_directions: [1, 1, -1, -1]
actors:
  - id: ego
    role: ego
    lane: 0
    position: 50.0
    initial_speed: 20.0
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 2
    position: 150.0
    initial_speed: 20.0
    acceleration: [-8.0, 3.0]
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

        let spec: ScenarioSpec = serde_saphyr::from_str(yaml).unwrap();
        assert_eq!(spec.get_num_lanes(), 4);
        assert_eq!(spec.get_lane_width(), 3.5);
        assert_eq!(spec.get_lane_direction(0), 1);
        assert_eq!(spec.get_lane_direction(2), -1);
    }

    /// The YAML road has two forms. A `t_junction` road writes back in the form it was read
    /// in, as the JSON of a scenario carries it. A road with keys of both forms, or a
    /// straight road with no `num_lanes`, gives a message that names the key.
    #[test]
    fn test_road_spec_yaml_gives_one_form_or_a_message_that_names_the_key() {
        let junction = "t_junction: {lane_width: 3.5, corner: 2.0, arm_length: 50.0}";
        let road: RoadSpec = serde_saphyr::from_str(junction).expect("a t_junction road parses");
        assert_eq!(
            serde_json::to_value(&road).expect("the road serializes"),
            serde_json::json!({"t_junction": {"lane_width": 3.5, "corner": 2.0, "arm_length": 50.0}})
        );

        let rows: &[(&str, &str, &str)] = &[
            (
                "t_junction with num_lanes",
                "num_lanes: 2\nt_junction: {lane_width: 3.5, corner: 2.0, arm_length: 50.0}",
                "`t_junction` and `num_lanes` cannot be in one road",
            ),
            (
                "straight road with no num_lanes",
                "lane_width: 3.5",
                "missing field `num_lanes`",
            ),
            (
                "t_junction with no arm_length",
                "t_junction: {lane_width: 3.5, corner: 2.0}",
                "missing field `arm_length`",
            ),
        ];
        for (name, yaml, expected) in rows {
            let err = serde_saphyr::from_str::<RoadSpec>(yaml)
                .expect_err(&format!("row '{name}' must not parse"))
                .to_string();
            assert!(err.contains(expected), "row '{name}': got {err}");
        }
    }

    /// An omitted `lane_directions` means every declared lane drives forward.
    #[test]
    fn test_road_spec_parse_resolves_lane_directions_against_num_lanes() {
        let rows: &[(&str, &str, &[i32])] = &[
            (
                "omitted, 3 lanes",
                "num_lanes: 3\nlane_width: 3.5",
                &[1, 1, 1],
            ),
            ("omitted, 1 lane", "num_lanes: 1\nlane_width: 3.5", &[1]),
            (
                "given, kept as written",
                "num_lanes: 4\nlane_width: 3.5\nlane_directions: [1, 1, -1, -1]",
                &[1, 1, -1, -1],
            ),
        ];

        for (name, yaml, expected) in rows {
            let road: RoadSpec = serde_saphyr::from_str(yaml)
                .unwrap_or_else(|e| panic!("row '{name}' must parse: {e}"));
            road.validate()
                .unwrap_or_else(|e| panic!("row '{name}' must be valid: {e}"));
            let road = road.as_straight().expect("a straight road");
            assert_eq!(road.lane_directions, *expected, "row '{name}'");
        }
    }

    /// The minimum turn radius is the exact kinematic
    /// `L / tan(δ_max)`, not the small-angle `L / δ_max`.
    #[test]
    fn test_min_turn_radius_is_exact() {
        let params = BicycleParams {
            wheelbase: 2.7,
            max_steering_angle: 0.6,
            max_steering_rate: 0.5,
        };
        let exact = 2.7 / 0.6_f64.tan();
        assert!((params.min_turn_radius() - exact).abs() < 1e-12);
        // The value docs/coordinate-systems.md used to advertise, 14 % out.
        let small_angle: f64 = 2.7 / 0.6;
        assert!((small_angle - 4.5).abs() < 1e-9);
        assert!((params.min_turn_radius() - 3.9466).abs() < 1e-4);
        // 14 % apart, which is the error the docs advertised.
        assert!(((small_angle / params.min_turn_radius()) - 1.140).abs() < 1e-3);
    }

    #[test]
    fn test_constraint_modes_unknown_shorthand() {
        // `enforce_al` (typo of `enforce_all`) used to deserialize
        // successfully as `Shorthand("enforce_al")` and the accessor's
        // `_ => ConstraintMode::Enforce` fallback made it behave as
        // `enforce_all` with no error and no warning — the exact inverse of
        // adversarial intent when the typo was e.g. `violate_al`. It is now a
        // parse error at deserialize time, naming the valid values.
        let err = serde_saphyr::from_str::<ConstraintModes>("enforce_al")
            .expect_err("a typo'd shorthand must not deserialize");
        let msg = err.to_string();
        assert!(
            msg.contains("enforce_al")
                && msg.contains("violate_all")
                && msg.contains("ignore_all")
                && msg.contains("enforce_all"),
            "error must name the bad value and the valid ones, got: {msg}"
        );

        // The three real values still deserialize and resolve correctly.
        for (input, expected) in [
            ("violate_all", ConstraintMode::Violate),
            ("ignore_all", ConstraintMode::Ignore),
            ("enforce_all", ConstraintMode::Enforce),
        ] {
            let modes: ConstraintModes = serde_saphyr::from_str(input).unwrap();
            assert_eq!(modes.min_ttc(), expected, "input {input}");
        }
    }

    /// A hyphenated typo of a shorthand value is a parse error
    /// naming the valid values — not a silent `enforce_all`, which is what a
    /// typo'd `violate_all` used to become (the exact inverse of the
    /// adversarial intent the user wrote).
    #[test]
    fn test_constraint_modes_hyphen_typo_is_a_parse_error() {
        let err = serde_saphyr::from_str::<ConstraintModes>("violate-all")
            .expect_err("'violate-all' (hyphen) must not silently become enforce_all");
        let msg = err.to_string();
        assert!(
            msg.contains("violate-all") && msg.contains("violate_all"),
            "error must name the bad value and suggest the real one, got: {msg}"
        );
    }

    /// Each key that the `Detailed` mapping form rejects, with the message
    /// that names it.
    ///
    /// - A typo'd key (`min_tcc` for `min_ttc`) used to deserialize
    ///   successfully — untagged + `#[serde(default)]` on every field meant
    ///   *any* mapping matched, and the misspelled key's real target silently
    ///   kept its default mode.
    /// - `max_acceleration` (report-only): no scenario type
    ///   lowers it, so `max_acceleration: enforce` gave a model that broke the
    ///   bound. The mode was a promise the solver did not keep.
    #[test]
    fn test_constraint_modes_detailed_rejects_each_bad_key() {
        let rows = [
            ("min_tcc: violate", "min_tcc"),
            (
                "max_acceleration: enforce",
                "max_acceleration takes no constraint mode",
            ),
            (
                "max_acceleration: violate",
                "max_acceleration takes no constraint mode",
            ),
        ];
        for (yaml, expected) in rows {
            let err = serde_saphyr::from_str::<ConstraintModes>(yaml)
                .expect_err(&format!("{yaml:?} must be rejected"));
            let msg = err.to_string();
            assert!(
                msg.contains(expected),
                "{yaml:?}: the error must contain {expected:?}, got: {msg}"
            );
        }
    }

    /// F3: the kinematic bicycle model cannot turn on a radius less than
    /// `R_min = wheelbase / tan(max_steering_angle)`. A path with a curve of a smaller radius
    /// is an invalid spec, and the parse says so before any solve. The message names the
    /// actor, the path, the radius of the curve and `R_min`.
    ///
    /// The spec is the F3 reproducer: `examples/merge_right_turn_obj_from_left.yaml` with a
    /// bicycle model of wheelbase 2.7 m. The ego drives `right_turn`. Its arc has the radius
    /// `lane_width / 2 + corner = 3.5 / 2 + 2.0 = 3.75` m. The NPC drives `straight_sb`, which
    /// has no curve. The rows put `R_min` far above 3.75 m, just above it and just below it.
    #[test]
    fn test_a_curve_tighter_than_the_turn_radius_is_an_invalid_spec() {
        let example = include_str!("../../examples/merge_right_turn_obj_from_left.yaml");
        // (max_steering_angle in rad, `R_min = 2.7 / tan(angle)` as the message gives it, or
        // `None` if the ego can drive the arc)
        let rows = [
            // 2.7 / tan(0.05) = 53.95 m.
            (0.05, Some("54.0")),
            // 2.7 / tan(0.62) = 3.782 m.
            (0.62, Some("3.8")),
            // 2.7 / tan(0.63) = 3.703 m.
            (0.63, None),
        ];
        for (angle, expected) in rows {
            let yaml = format!(
                "coordinate_system: bicycle\nbicycle_config: {{ default_wheelbase: 2.7, \
                 default_max_steering_angle: {angle}, default_max_steering_rate: 0.5 }}\n{example}"
            );
            match (expected, crate::dsl::parser::parse_yaml(&yaml)) {
                (None, Ok(_)) => {}
                (Some(r_min), Err(crate::error::ScenarioGenError::InvalidSpec(message))) => {
                    let r_min = format!("{r_min} m");
                    for part in ["`ego`", "`right_turn`", "3.75 m", r_min.as_str()] {
                        assert!(
                            message.contains(part),
                            "angle {angle}: `{part}` is not in the message: {message}"
                        );
                    }
                }
                (expected, result) => panic!(
                    "angle {angle}: expected R_min {expected:?}, got {:?}",
                    result.map(|_| ())
                ),
            }
        }
    }
}
