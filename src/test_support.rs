//! `ScenarioSpec` fixtures for unit tests.
//!
//! `spec` and `actor` hold the one copy of the default values. A test that needs
//! another value uses struct-update syntax, for example
//! `ScenarioSpec { road: None, ..cut_in_left_spec() }`. A new field of `ScenarioSpec`
//! or `ActorSpec` is added here and nowhere else.

use crate::dsl::types::{
    ActorRole, ActorSpec, ConstraintModes, CoordinateSystem, LaneChangeConfig, LaneChangeDirection,
    OptimizationTarget, RoadSpec, RulesSpec, ScenarioBehavior, ScenarioSpec, ScenarioType,
    StraightRoadSpec, ValueOrRange,
};
use std::collections::HashMap;

/// An actor with acceleration `[-8, 3]`, direction `+1`, and no behavior,
/// lane change or bicycle parameters.
pub(crate) fn actor(
    id: &str,
    role: ActorRole,
    lane: usize,
    position: ValueOrRange,
    speed: ValueOrRange,
) -> ActorSpec {
    ActorSpec {
        id: id.to_string(),
        distance_to_zone: None,
        role,
        lane,
        position,
        initial_speed: speed,
        acceleration: ValueOrRange::Range([-8.0, 3.0]),
        speed_limits: None,
        path: None,
        behavior: HashMap::new(),
        lane_changes: vec![],
        bicycle_params: None,
        dimensions: None,
    }
}

/// A road with `lane_directions.len()` lanes of 3.5 m.
pub(crate) fn road(lane_directions: Vec<i32>) -> RoadSpec {
    RoadSpec::Straight(StraightRoadSpec {
        num_lanes: lane_directions.len(),
        lane_width: 3.5,
        lane_directions,
        road_length: None,
    })
}

/// A spec of `scenario_type` with `actors`: 0.5 s steps, 10 s, `min_ttc` 3 s,
/// `min_distance` 5 m, no road, one scenario, Cartesian, and no optional constraints.
pub(crate) fn spec(scenario_type: ScenarioType, actors: Vec<ActorSpec>) -> ScenarioSpec {
    ScenarioSpec {
        scenario_type,
        time_step: 0.5,
        duration: 10.0,
        actors,
        min_ttc: Some(3.0),
        min_distance: Some(5.0),
        road: None,
        num_scenarios: 1,
        constraint_modes: ConstraintModes::default(),
        optimization_target: OptimizationTarget::None,
        optimize: None,
        max_acceleration: None,
        max_deceleration: None,
        max_velocity: None,
        min_velocity: None,
        min_lateral_distance: None,
        max_relative_velocity: None,
        max_lateral_acceleration: 2.0,
        coordinate_system: CoordinateSystem::Cartesian,
        bicycle_config: None,
        rules: RulesSpec::default(),
        pet: None,
        behavior: ScenarioBehavior::default(),
    }
}

fn lane_change(
    direction: LaneChangeDirection,
    start_time: [f64; 2],
    duration: [f64; 2],
) -> LaneChangeConfig {
    LaneChangeConfig {
        direction,
        start_time: ValueOrRange::Range(start_time),
        duration: ValueOrRange::Range(duration),
    }
}

/// Ego in lane 1; the npc starts in lane 0 and changes left into lane 1. Two-lane road, both
/// lanes forward.
///
/// The name is older than D1 (a). On `road_fwd` lane 0 is on the right of lane 1, thus this is
/// a cut-in from the right. The lanes stay: many tests read the ego in lane 1 and the npc in
/// lane 0.
pub(crate) fn cut_in_left_spec() -> ScenarioSpec {
    let ego = actor(
        "ego",
        ActorRole::Ego,
        1,
        ValueOrRange::Value(50.0),
        ValueOrRange::Value(15.0),
    );
    let npc = ActorSpec {
        lane_changes: vec![lane_change(
            LaneChangeDirection::Left,
            [2.5, 7.5],
            [3.0, 4.0],
        )],
        ..actor(
            "npc",
            ActorRole::Npc,
            0,
            ValueOrRange::Range([60.0, 80.0]),
            ValueOrRange::Range([12.0, 14.0]),
        )
    };
    ScenarioSpec {
        road: Some(road(vec![1, 1])),
        ..spec(ScenarioType::EnterLead, vec![ego, npc])
    }
}

/// Ego in lane 0; the npc starts in lane 1 and changes right into lane 0. Two-lane road, both
/// lanes forward. The name is older than D1 (a): lane 1 is on the left of lane 0, thus this is
/// a cut-in from the left (see [`cut_in_left_spec`]).
pub(crate) fn cut_in_right_spec() -> ScenarioSpec {
    let mut spec = cut_in_left_spec();
    spec.actors[0].lane = 0;
    spec.actors[1].lane = 1;
    spec.actors[1].lane_changes[0].direction = LaneChangeDirection::Right;
    spec
}

/// The roles of a `pass` spec.
fn pass_roles(passer: &str, passed: &str) -> ScenarioBehavior {
    ScenarioBehavior {
        passer: Some(passer.to_string()),
        passed: Some(passed.to_string()),
        ..ScenarioBehavior::default()
    }
}

/// `pass`: ego and a faster npc behind it in lane 1; the npc (the passer) changes right to
/// lane 0, then left back to lane 1. On `road_fwd` this is a pass on the right.
pub(crate) fn pass_spec() -> ScenarioSpec {
    let ego = ActorSpec {
        acceleration: ValueOrRange::Range([-3.0, 2.0]),
        ..actor(
            "ego",
            ActorRole::Ego,
            1,
            ValueOrRange::Value(50.0),
            ValueOrRange::Value(15.0),
        )
    };
    let npc = ActorSpec {
        acceleration: ValueOrRange::Range([-3.0, 4.0]),
        lane_changes: vec![
            lane_change(LaneChangeDirection::Right, [2.0, 3.0], [1.5, 2.0]),
            lane_change(LaneChangeDirection::Left, [6.0, 7.0], [1.5, 2.0]),
        ],
        ..actor(
            "npc",
            ActorRole::Npc,
            1,
            ValueOrRange::Range([30.0, 40.0]),
            ValueOrRange::Range([18.0, 22.0]),
        )
    };
    ScenarioSpec {
        min_ttc: Some(2.0),
        road: Some(road(vec![1, 1])),
        behavior: pass_roles("npc", "ego"),
        ..spec(ScenarioType::Pass, vec![ego, npc])
    }
}

/// `pass`: an ego (the passer) that changes left into lane 1 and then right back to lane 0, a
/// slow npc ahead in its lane, and an oncoming npc in lane 1 (`behavior.oncoming`). The road
/// has lane directions `[1, -1]`.
pub(crate) fn pass_with_oncoming_spec() -> ScenarioSpec {
    let ego = ActorSpec {
        acceleration: ValueOrRange::Range([-5.0, 3.0]),
        lane_changes: vec![
            lane_change(LaneChangeDirection::Left, [2.0, 3.0], [2.0, 3.0]),
            lane_change(LaneChangeDirection::Right, [6.0, 7.0], [2.0, 3.0]),
        ],
        ..actor(
            "ego",
            ActorRole::Ego,
            0,
            ValueOrRange::Value(0.0),
            ValueOrRange::Value(15.0),
        )
    };
    let slow_npc = ActorSpec {
        acceleration: ValueOrRange::Range([-3.0, 1.0]),
        ..actor(
            "slow_npc",
            ActorRole::Npc,
            0,
            ValueOrRange::Range([40.0, 60.0]),
            ValueOrRange::Range([8.0, 10.0]),
        )
    };
    let oncoming_npc = ActorSpec {
        acceleration: ValueOrRange::Range([-2.0, 1.0]),
        ..actor(
            "oncoming_npc",
            ActorRole::Npc,
            1,
            ValueOrRange::Range([150.0, 180.0]),
            ValueOrRange::Range([12.0, 15.0]),
        )
    };
    ScenarioSpec {
        min_ttc: Some(2.0),
        road: Some(road(vec![1, -1])),
        behavior: ScenarioBehavior {
            oncoming: Some("oncoming_npc".to_string()),
            ..pass_roles("ego", "slow_npc")
        },
        ..spec(ScenarioType::Pass, vec![ego, slow_npc, oncoming_npc])
    }
}

/// An ego and a pedestrian that crosses from the right of the ego to its left
/// (`right_to_left`: from `d < 0` to `d > road_width` on `road_fwd`). Two-lane road.
pub(crate) fn pedestrian_crossing_spec() -> ScenarioSpec {
    let ego = ActorSpec {
        acceleration: ValueOrRange::Range([-3.0, 2.0]),
        ..actor(
            "ego",
            ActorRole::Ego,
            0,
            ValueOrRange::Value(0.0),
            ValueOrRange::Value(10.0),
        )
    };
    let pedestrian = ActorSpec {
        acceleration: ValueOrRange::Range([-1.0, 1.0]),
        behavior: HashMap::from([("direction".to_string(), serde_json::json!("right_to_left"))]),
        ..actor(
            "pedestrian",
            ActorRole::Pedestrian,
            0,
            ValueOrRange::Value(50.0),
            ValueOrRange::Range([0.8, 1.5]),
        )
    };
    ScenarioSpec {
        min_ttc: Some(2.0),
        min_distance: Some(2.0),
        road: Some(road(vec![1, 1])),
        ..spec(ScenarioType::PedestrianCrossing, vec![ego, pedestrian])
    }
}

/// A one-step pedestrian spec on a one-lane road, with the pedestrian at `ped_position`.
/// Every quantity is a fixed value except the accelerations.
pub(crate) fn pedestrian_boundary_spec(ped_position: f64) -> ScenarioSpec {
    let mut spec = pedestrian_crossing_spec();
    spec.time_step = 1.0;
    spec.duration = 1.0;
    spec.road = Some(road(vec![1]));
    spec.actors[1].behavior = HashMap::new();
    spec.actors[1].position = ValueOrRange::Value(ped_position);
    spec.actors[1].initial_speed = ValueOrRange::Value(1.0);
    spec
}

/// Ego and npc in lane 1, the npc 50 m ahead and slower. Five seconds. Two-lane road.
pub(crate) fn two_actor_same_lane_spec() -> ScenarioSpec {
    let ego = actor(
        "ego",
        ActorRole::Ego,
        1,
        ValueOrRange::Value(50.0),
        ValueOrRange::Value(20.0),
    );
    let npc = actor(
        "npc",
        ActorRole::Npc,
        1,
        ValueOrRange::Value(100.0),
        ValueOrRange::Value(15.0),
    );
    ScenarioSpec {
        duration: 5.0,
        road: Some(road(vec![1, 1])),
        ..spec(ScenarioType::EnterLead, vec![ego, npc])
    }
}

/// [`two_actor_same_lane_spec`] with the npc moved to lane 0.
pub(crate) fn two_actor_diff_lane_spec() -> ScenarioSpec {
    let mut spec = two_actor_same_lane_spec();
    spec.actors[1].lane = 0;
    spec
}

/// One ego in lane 1 and no road. Five seconds. Not valid for any scenario type.
pub(crate) fn single_ego_spec() -> ScenarioSpec {
    let ego = actor(
        "ego",
        ActorRole::Ego,
        1,
        ValueOrRange::Value(50.0),
        ValueOrRange::Value(15.0),
    );
    ScenarioSpec {
        duration: 5.0,
        ..spec(ScenarioType::EnterLead, vec![ego])
    }
}
