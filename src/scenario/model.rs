//! Output data structures representing a generated scenario.
//!
//! A [`Scenario`] contains actor trajectories (position, velocity, acceleration
//! at each time step) plus validation metrics (TTC, distance, violations).

use crate::dsl::types::{ActorDimensions, ActorRole, RoadSpec};
use serde::{Deserialize, Serialize};

/// Complete scenario with all actor trajectories
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Scenario {
    /// Unique scenario identifier
    pub scenario_id: String,

    /// Type of scenario (e.g., "cut_in_left")
    pub scenario_type: String,

    /// Time discretization step (seconds)
    pub time_step: f64,

    /// Total duration (seconds)
    pub duration: f64,

    /// Road specification
    pub road: RoadSpec,

    /// All actors and their trajectories
    pub actors: Vec<ActorTrajectory>,

    /// Validation information
    pub validation: ValidationInfo,

    /// Optimization result (present only when --optimize was used)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimization: Option<OptimizationInfo>,
}

/// Trajectory of a single actor through the scenario
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ActorTrajectory {
    /// Actor identifier (e.g., "ego", "npc")
    pub id: String,

    /// Actor role
    pub role: ActorRole,

    /// Size of the actor. The extraction copies it from the spec (the `dimensions` key, or the
    /// default for the role). The OpenSCENARIO export writes it as the `BoundingBox`. JSON
    /// without this key reads as the vehicle size.
    #[serde(default)]
    pub dimensions: ActorDimensions,

    /// Sequence of states over time
    pub states: Vec<State>,
}

/// State of an actor at a specific time
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct State {
    /// Time (seconds from start)
    pub time: f64,

    /// Cartesian coordinates
    pub cartesian: CartesianState,

    /// The state in the path frame of the actor. The extraction of a solved scenario always
    /// fills it. It is `None` for a state that [`State::new`] makes, and for JSON that does not
    /// have the `frenet` key.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frenet: Option<FrenetState>,
}

/// The state of an actor in the frame of its path.
///
/// `s` is the distance along the reference line of the path. `d` is the lateral offset from
/// the reference line, positive to the left of the reference direction. On the straight road
/// the path is `"road"`, and its reference line is the road edge `y = 0` in the `+x`
/// direction. Thus `s = x`, `d = y`, `s_dot = vx`, `d_dot = vy`, `s_ddot = ax` and
/// `d_ddot = ay` there.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FrenetState {
    /// The id of the path of the actor
    pub path: String,

    /// Distance along the reference line of the path (meters)
    pub s: f64,

    /// Lateral offset from the reference line, positive to the left (meters)
    pub d: f64,

    /// Rate of change of `s` (m/s)
    pub s_dot: f64,

    /// Rate of change of `d` (m/s)
    pub d_dot: f64,

    /// Rate of change of `s_dot` (m/s²)
    pub s_ddot: f64,

    /// Rate of change of `d_dot` (m/s²)
    pub d_ddot: f64,

    /// Heading of the actor in the world frame (radians, counter-clockwise from `+x`, in
    /// `(-π, π]`). It is the heading of the path tangent at `s` plus the heading of the actor
    /// relative to that tangent:
    ///
    /// - Cartesian model: `atan2(d_dot, s_dot)`.
    /// - Bicycle model: the model heading `θ` for an actor with `direction: 1`, and `π - θ`
    ///   for an actor with `direction: -1`, because `vy = v̄·θ` and `vx = -v` for that actor.
    /// - Pedestrian: `atan2(d_dot, s_dot)`.
    ///
    /// If `s_dot` and `d_dot` are both zero, the cartesian model and the pedestrian use the
    /// travel direction of the actor: `0` for `direction: 1`, `π` for `direction: -1`, `π/2`
    /// for a pedestrian that crosses `left_to_right` and `-π/2` for `right_to_left`.
    pub heading: f64,
}

/// Cartesian coordinate state
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CartesianState {
    /// Position in world coordinates
    pub position: Position,

    /// Velocity
    pub velocity: Velocity,

    /// Acceleration
    pub acceleration: Acceleration,

    /// Current lane (derived from y-position or t-offset)
    pub lane: usize,
}

/// 2D position
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Position {
    /// Longitudinal position (along road, meters)
    pub x: f64,

    /// Lateral position (across lanes, meters)
    pub y: f64,
}

/// 2D velocity
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Velocity {
    /// Longitudinal velocity (m/s)
    pub vx: f64,

    /// Lateral velocity (m/s, non-zero during lane changes)
    pub vy: f64,
}

/// 2D acceleration
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Acceleration {
    /// Longitudinal acceleration (m/s²)
    pub ax: f64,

    /// Lateral acceleration (m/s², for lane changes)
    pub ay: f64,
}

/// Result of an optimization run, attached to a [`Scenario`] when `--optimize` is used.
///
/// Contains the optimization target that was requested and the optimal objective
/// value found by the Z3 Optimize solver (e.g. minimum distance in metres,
/// minimum TTC in seconds).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OptimizationInfo {
    /// Optimization target that was used
    pub target: String,

    /// Optimal value found by Z3 Optimize (e.g., minimum distance in meters)
    pub optimal_value: Option<f64>,

    /// The two actor ids that the objective reads. Present only when the spec has an
    /// `optimize:` key. If it is absent, the objective reads all pairs of actors.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actors: Option<[String; 2]>,
}

/// Render an optional validation metric for human-facing output.
///
/// A metric that was never evaluated renders as `not evaluated` rather than as
/// a number, so it can never be mistaken for a measurement.
#[must_use]
pub fn format_optional_metric(value: Option<f64>, unit: &str) -> String {
    value.map_or_else(|| "not evaluated".to_string(), |v| format!("{v:.2}{unit}"))
}

/// Validation information for the scenario
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationInfo {
    /// Minimum time-to-collision observed (seconds).
    ///
    /// `None` means the metric was never evaluated (no pair of actors was ever
    /// in a comparable configuration), which is distinct from "very safe".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_ttc: Option<f64>,

    /// Minimum longitudinal distance observed (meters).
    ///
    /// `None` means the metric was never evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_distance: Option<f64>,

    /// Whether all constraints were satisfied
    pub all_constraints_satisfied: bool,

    /// List of any safety violations detected, as text. Each entry is the
    /// `Display` text of the entry at the same index of [`Self::violations`].
    #[serde(default)]
    pub safety_violations: Vec<String>,

    /// The safety violations as data: time, actor IDs, kind and message.
    /// Absent from the JSON when there is no violation.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub violations: Vec<Violation>,

    /// Maximum acceleration observed (m/s²)
    #[serde(default)]
    pub max_acceleration: f64,

    /// Maximum deceleration observed (m/s², negative value)
    #[serde(default)]
    pub max_deceleration: f64,

    /// List of acceleration constraint violations
    #[serde(default)]
    pub acceleration_violations: Vec<String>,
}

/// One safety violation that the validator found.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Violation {
    /// The time of the violation (seconds). For a violation between two steps,
    /// the time of the first step.
    pub time: f64,

    /// The IDs of the actors in the violation, in the order of the message.
    pub actors: Vec<String>,

    /// The check that failed.
    pub kind: ViolationKind,

    /// The full text of the violation, as in `safety_violations`.
    pub message: String,
}

impl std::fmt::Display for Violation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

/// The check that a [`Violation`] failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ViolationKind {
    /// The longitudinal gap of a same-lane pair is below `min_distance`.
    Distance,
    /// The TTC of a same-lane pair is below `min_ttc`.
    Ttc,
    /// The lateral gap of a pair is below `min_lateral_distance`.
    LateralDistance,
    /// The speed difference of a pair is above `max_relative_velocity`.
    RelativeVelocity,
    /// The speed of an actor is outside `min_velocity` or `max_velocity`.
    Velocity,
    /// An actor is inside the distance box around a pedestrian.
    PedestrianDistanceBox,
    /// An actor passes through the distance box of a pedestrian between two steps.
    PedestrianBoxTunnelling,
    /// The TTC of an actor to a pedestrian is below `min_ttc`.
    PedestrianTtc,
}

impl Scenario {
    /// Create a new scenario with basic metadata
    pub fn new(scenario_type: String, time_step: f64, duration: f64, road: RoadSpec) -> Self {
        Self {
            scenario_id: uuid::Uuid::new_v4().to_string(),
            scenario_type,
            time_step,
            duration,
            road,
            actors: Vec::new(),
            optimization: None,
            validation: ValidationInfo {
                min_ttc: None,
                min_distance: None,
                all_constraints_satisfied: false,
                safety_violations: Vec::new(),
                violations: Vec::new(),
                max_acceleration: 0.0,
                max_deceleration: 0.0,
                acceleration_violations: Vec::new(),
            },
        }
    }

    /// Add an actor trajectory to the scenario
    pub fn add_actor(&mut self, trajectory: ActorTrajectory) {
        self.actors.push(trajectory);
    }

    /// Get trajectory for a specific actor
    pub fn get_actor(&self, id: &str) -> Option<&ActorTrajectory> {
        self.actors.iter().find(|a| a.id == id)
    }
}

impl ActorTrajectory {
    /// Create a new actor trajectory.
    ///
    /// `role` is a string (`"ego"`/`"npc"`/`"pedestrian"`) rather than an
    /// [`ActorRole`] directly so callers can keep passing the same string
    /// that the crate-internal `CoordinateEncoder::extract_actor_trajectory`
    /// already threads through; it is parsed here. An unrecognised string
    /// (never produced by any caller in this crate) falls back to `Npc`
    /// rather than panicking.
    ///
    /// `role` is taken by value, matching `id`, even though it is only read
    /// via `as_str()` here: changing it to `&str` would ripple into every
    /// coordinate encoder's `extract_actor_trajectory`, most of which are
    /// outside this change's remit.
    #[allow(clippy::needless_pass_by_value)]
    pub fn new(id: String, role: String) -> Self {
        let role = match role.as_str() {
            "ego" => ActorRole::Ego,
            "pedestrian" => ActorRole::Pedestrian,
            _ => ActorRole::Npc,
        };
        Self {
            id,
            role,
            dimensions: ActorDimensions::default_for(role),
            states: Vec::new(),
        }
    }

    /// Add a state to the trajectory
    pub fn add_state(&mut self, state: State) {
        self.states.push(state);
    }

    /// Get state at a specific time index
    pub fn state_at(&self, index: usize) -> Option<&State> {
        self.states.get(index)
    }

    /// Get the number of time steps
    pub fn num_steps(&self) -> usize {
        self.states.len()
    }
}

impl State {
    /// Create a new state with Cartesian coordinates (backward compatible)
    pub fn new(
        time: f64,
        position: Position,
        velocity: Velocity,
        acceleration: Acceleration,
        lane: usize,
    ) -> Self {
        Self {
            time,
            cartesian: CartesianState {
                position,
                velocity,
                acceleration,
                lane,
            },
            frenet: None,
        }
    }

    /// Get Cartesian position
    pub fn get_position(&self) -> Option<Position> {
        Some(self.cartesian.position.clone())
    }

    /// Get Cartesian velocity
    pub fn get_velocity(&self) -> Option<Velocity> {
        Some(self.cartesian.velocity.clone())
    }

    /// Get lane number
    pub fn get_lane(&self) -> Option<usize> {
        Some(self.cartesian.lane)
    }

    // Convenience methods for backward compatibility

    /// Get position
    pub fn position(&self) -> &Position {
        &self.cartesian.position
    }

    /// Get velocity
    pub fn velocity(&self) -> &Velocity {
        &self.cartesian.velocity
    }

    /// Get acceleration
    pub fn acceleration(&self) -> &Acceleration {
        &self.cartesian.acceleration
    }

    /// Get lane
    pub fn lane(&self) -> usize {
        self.cartesian.lane
    }
}

impl Position {
    /// Create a new position
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Compute Euclidean distance to another position
    pub fn distance_to(&self, other: &Position) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    /// Longitudinal distance (x-axis only)
    pub fn longitudinal_distance_to(&self, other: &Position) -> f64 {
        (self.x - other.x).abs()
    }

    /// Lateral distance (y-axis only)
    pub fn lateral_distance_to(&self, other: &Position) -> f64 {
        (self.y - other.y).abs()
    }
}

impl Velocity {
    /// Create a new velocity
    pub fn new(vx: f64, vy: f64) -> Self {
        Self { vx, vy }
    }

    /// Compute speed (magnitude of velocity)
    pub fn speed(&self) -> f64 {
        self.vx.hypot(self.vy)
    }
}

impl Acceleration {
    /// Create a new acceleration
    pub fn new(ax: f64, ay: f64) -> Self {
        Self { ax, ay }
    }

    /// Compute acceleration magnitude
    pub fn magnitude(&self) -> f64 {
        self.ax.hypot(self.ay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::StraightRoadSpec;

    #[test]
    fn test_scenario_creation() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let scenario = Scenario::new("cut_in_left".to_string(), 0.5, 10.0, road);

        assert_eq!(scenario.scenario_type, "cut_in_left");
        assert_eq!(scenario.time_step, 0.5);
        assert_eq!(scenario.duration, 10.0);
        assert_eq!(scenario.road.expect_straight().num_lanes, 2);
        assert_eq!(scenario.road.lane_width(), 3.5);
        assert!(!scenario.scenario_id.is_empty());
    }

    #[test]
    fn test_actor_trajectory() {
        let mut traj = ActorTrajectory::new("ego".to_string(), "ego".to_string());

        let state = State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        );

        traj.add_state(state);
        assert_eq!(traj.num_steps(), 1);
        assert_eq!(traj.state_at(0).unwrap().time, 0.0);
    }

    #[test]
    fn test_position_distance() {
        let p1 = Position::new(0.0, 0.0);
        let p2 = Position::new(3.0, 4.0);

        assert_eq!(p1.distance_to(&p2), 5.0);
        assert_eq!(p1.longitudinal_distance_to(&p2), 3.0);
        assert_eq!(p1.lateral_distance_to(&p2), 4.0);
    }

    #[test]
    fn test_velocity_speed() {
        let v = Velocity::new(3.0, 4.0);
        assert_eq!(v.speed(), 5.0);
    }

    #[test]
    fn test_json_serialization() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.5, 10.0, road);

        let mut ego_traj = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego_traj.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));

        scenario.add_actor(ego_traj);

        // Test serialization
        let json = serde_json::to_string_pretty(&scenario).unwrap();
        println!("Serialized scenario:\n{}", json);

        // Test deserialization
        let deserialized: Scenario = serde_json::from_str(&json).unwrap();
        assert_eq!(deserialized.scenario_type, "cut_in_left");
        assert_eq!(deserialized.actors.len(), 1);
        assert_eq!(deserialized.road.expect_straight().num_lanes, 2);
        assert_eq!(deserialized.road.lane_width(), 3.5);
    }
}
