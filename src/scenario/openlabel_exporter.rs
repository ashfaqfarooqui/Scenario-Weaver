//! OpenLabel 1.0.0 export for scenario metadata and semantic tags

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::FRAC_PI_4;

use serde::Serialize;

use crate::dsl::types::{ActorRole, RoadSpec, StraightRoadSpec, TJunctionSpec};
use crate::error::{Result, ScenarioGenError};
use crate::road::{compile, Path, RoadNetwork};
use crate::scenario::model::{Scenario, State};

// ---------------------------------------------------------------------------
// JSON structure
// ---------------------------------------------------------------------------

#[derive(Serialize)]
struct OpenLabelFile {
    openlabel: OpenLabelRoot,
}

#[derive(Serialize)]
struct OpenLabelRoot {
    metadata: OpenLabelMetadata,
    ontologies: BTreeMap<String, OpenLabelOntology>,
    objects: BTreeMap<String, OpenLabelObject>,
    frames: BTreeMap<String, OpenLabelFrame>,
    tags: BTreeMap<String, OpenLabelTag>,
}

#[derive(Serialize)]
struct OpenLabelOntology {
    uri: &'static str,
}

/// OpenLABEL `metadata` object. Only real ASAM OpenLABEL 1.0.0 schema fields
/// (`schema_version`, `file_version`, `annotator`, `comment`) sit at the top
/// level; everything this project adds that the schema does not define lives
/// under the namespaced `scenario_weaver` extension object instead of as
/// bare, non-schema PascalCase keys.
#[derive(Serialize)]
struct OpenLabelMetadata {
    schema_version: &'static str,
    file_version: &'static str,
    annotator: &'static str,
    comment: String,
    scenario_weaver: ScenarioWeaverExtension,
}

/// Non-schema extension metadata, namespaced under `metadata.scenario_weaver`
/// so it cannot be mistaken for part of the ASAM OpenLABEL schema itself.
///
/// `creator` is derived from the crate's own version at compile time
/// (`env!("CARGO_PKG_VERSION")`), never a hand-written year baked into a
/// `&'static str`, so it cannot go stale. Fields that carry no real
/// information — an always-empty `Image`, a `ScenarioDatabase` name with no
/// referent, and `Name`/`Description` fields that would only duplicate
/// `scenario_id`/`comment` one level up — are dropped rather than
/// namespaced.
#[derive(Serialize)]
struct ScenarioWeaverExtension {
    scenario_id: String,
    create_date: String,
    modify_date: String,
    creator: String,
    generator: GeneratorInfo,
}

#[derive(Serialize)]
struct GeneratorInfo {
    name: &'static str,
    version: &'static str,
}

/// One tracked object (actor), keyed by a stable per-scenario numeric uid in
/// `OpenLabelRoot::objects`. `name` matches the corresponding `.xosc`
/// `<ScenarioObject name="...">` exactly (both derive from `ActorTrajectory::id`
/// via `xosc_exporter::export_to_xosc_impl`'s `add_vehicle`/`add_pedestrian`
/// calls), which is what makes the `.ol.json` and `.xosc` for one scenario
/// joinable by name.
#[derive(Serialize)]
struct OpenLabelObject {
    name: String,
    #[serde(rename = "type")]
    object_type: &'static str,
}

/// One timestep. Keyed by a stable per-scenario frame index in
/// `OpenLabelRoot::frames`.
#[derive(Serialize)]
struct OpenLabelFrame {
    frame_properties: OpenLabelFrameProperties,
    objects: BTreeMap<String, OpenLabelFrameObjectEntry>,
}

#[derive(Serialize)]
struct OpenLabelFrameProperties {
    timestamp: String,
}

#[derive(Serialize)]
struct OpenLabelFrameObjectEntry {
    object_data: OpenLabelObjectData,
}

#[derive(Serialize)]
struct OpenLabelObjectData {
    vec: Vec<OpenLabelVec>,
}

#[derive(Serialize)]
struct OpenLabelVec {
    name: &'static str,
    val: Vec<f64>,
}

#[derive(Serialize)]
struct OpenLabelTag {
    #[serde(rename = "type")]
    tag_type: String,
    ontology_uid: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    tag_data: Option<TagData>,
}

#[derive(Serialize)]
struct TagData {
    num: Vec<TagValue>,
}

#[derive(Serialize)]
struct TagValue {
    #[serde(rename = "type")]
    val_type: &'static str,
    val: u32,
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Export a scenario to OpenLabel 1.0.0 JSON format.
pub fn export_to_openlabel(scenario: &Scenario) -> Result<String> {
    let now = crate::scenario::model::file_date().to_rfc3339();
    let scenario_id = format!("SW-{}", scenario.scenario_id.to_uppercase());
    let comment = format!(
        "Generated {} scenario with {} actor(s)",
        scenario.scenario_type,
        scenario.actors.len()
    );

    let metadata = OpenLabelMetadata {
        schema_version: "1.0.0",
        file_version: "1.0",
        annotator: "ScenarioWeaver",
        comment,
        scenario_weaver: ScenarioWeaverExtension {
            scenario_id,
            create_date: now.clone(),
            modify_date: now,
            creator: format!("ScenarioWeaver-{}", env!("CARGO_PKG_VERSION")),
            generator: GeneratorInfo {
                name: "ScenarioWeaver",
                version: env!("CARGO_PKG_VERSION"),
            },
        },
    };

    let mut ontologies = BTreeMap::new();
    ontologies.insert(
        "0".to_string(),
        OpenLabelOntology {
            uri:
                "https://openlabel.asam.net/V1-0-0/ontologies/openlabel_ontology_scenario_tags.ttl",
        },
    );

    let (objects, frames) = build_objects_and_frames(scenario);
    let tags = build_tags(scenario);

    let file = OpenLabelFile {
        openlabel: OpenLabelRoot {
            metadata,
            ontologies,
            objects,
            frames,
            tags,
        },
    };

    serde_json::to_string_pretty(&file)
        .map_err(|e| ScenarioGenError::OpenLabelExport(e.to_string()))
}

// ---------------------------------------------------------------------------
// Tag helpers
// ---------------------------------------------------------------------------

/// Minimum absolute acceleration (m/s²) to emit MotionAccelerate/MotionDecelerate tags.
/// Chosen above typical sensor noise floor to avoid tagging near-constant-speed trajectories.
const ACCELERATION_TAG_THRESHOLD: f64 = 0.5;

/// The tags of the scenario, from the ASAM OpenLABEL 1.0.0 scenario tag ontology
/// (`openlabel_ontology_scenario_tags.ttl`). The tags of the actors and of their motion are the
/// same on each road form. The road form adds its own tags: [`straight_road_tags`] and
/// [`t_junction_tags`].
fn build_tags(scenario: &Scenario) -> BTreeMap<String, OpenLabelTag> {
    let mut tags: Vec<OpenLabelTag> = Vec::new();

    // Motion: map scenario type to ontology motion tag
    let motion_tag = match scenario.scenario_type.as_str() {
        "enter_lead" => "MotionCutIn",
        "exit_lead" => "MotionCutOut",
        "pass" => "MotionOvertake",
        t if t.contains("pedestrian") => "MotionWalk",
        _ => "MotionDrive",
    };
    tags.push(simple_tag(motion_tag));

    // Motion: lane change direction(s) detected from trajectories
    if has_lane_change_left(scenario) {
        tags.push(simple_tag("MotionLaneChangeLeft"));
    }
    if has_lane_change_right(scenario) {
        tags.push(simple_tag("MotionLaneChangeRight"));
    }

    // Motion: accelerate/decelerate detected from the acceleration along the path
    if has_acceleration(scenario) {
        tags.push(simple_tag("MotionAccelerate"));
    }
    if has_deceleration(scenario) {
        tags.push(simple_tag("MotionDecelerate"));
    }

    // Vehicle types — only when at least one non-pedestrian actor exists
    if scenario
        .actors
        .iter()
        .any(|a| a.role != ActorRole::Pedestrian)
    {
        tags.push(simple_tag("VehicleCar"));
    }

    // Human roles — conditional on actor roles
    if scenario.actors.iter().any(|a| a.role == ActorRole::Ego) {
        tags.push(simple_tag("HumanDriver"));
    }
    if scenario
        .actors
        .iter()
        .any(|a| a.role == ActorRole::Pedestrian)
    {
        tags.push(simple_tag("HumanPedestrian"));
    }

    // Special structure — pedestrian crossing
    if scenario.scenario_type.contains("pedestrian") {
        tags.push(simple_tag("SpecialStructurePedestrianCrossing"));
    }

    // ZoneSchool: emit when a school_zone scenario type is added

    match &scenario.road {
        RoadSpec::Straight(road) => tags.extend(straight_road_tags(road)),
        RoadSpec::TJunction(junction) => tags.extend(t_junction_tags(scenario, junction)),
    }

    tags.into_iter().map(|t| (t.tag_type.clone(), t)).collect()
}

/// The tags of a straight road: the travel direction and the lane count.
fn straight_road_tags(road: &StraightRoadSpec) -> Vec<OpenLabelTag> {
    debug_assert_eq!(
        road.num_lanes,
        road.lane_directions.len(),
        "RoadSpec invariant violated: num_lanes != lane_directions.len()"
    );

    let mut tags: Vec<OpenLabelTag> = Vec::new();

    // A `RoadTypeMotorway`/`RoadTypeDistributor`/`RoadTypeMinor` classification
    // inferred here from lane count and directionality alone would be pushed
    // under the ontology URI as if it were a real classification. It would not
    // be: a 3-lane `cut_in_left` and a 2-lane `pedestrian_crossing` would land
    // in different buckets purely from lane count, with nothing behind the
    // label but a guess. ASAM OpenLABEL's ontology mechanism is meant for
    // vocabularies a project actually defines and stands behind (confirmed against
    // https://www.asam.net/standards/detail/openlabel/: "organizations can import
    // their own ontologies... rather than relying on predefined classifications"),
    // not a proxy computed from unrelated fields. Emitting no road-type tag is more
    // honest than emitting a wrong one. A `road_class` field on `RoadSpec` would let
    // this be introduced correctly.

    // Lane travel direction — only emit when every lane agrees on a single
    // direction. A bidirectional road (mixed `+1`/`-1`) has no single travel
    // direction to report; emitting both `TravelDirectionRight` and
    // `TravelDirectionLeft` for every such road would convey nothing.
    let lane_count = road.lane_directions.len();
    if lane_count > 0 {
        let all_right = road.lane_directions.iter().all(|&d| d == 1);
        let all_left = road.lane_directions.iter().all(|&d| d == -1);
        // Only the most specific tag (OpenLABEL 1.0.0 §8.2.1): both tags are
        // subclasses of `LaneSpecificationTravelDirection`, which is implied.
        if all_right {
            tags.push(simple_tag("TravelDirectionRight"));
        } else if all_left {
            tags.push(simple_tag("TravelDirectionLeft"));
        }
    }

    // Lane count with tag_data
    tags.push(OpenLabelTag {
        tag_type: "LaneSpecificationLaneCount".to_string(),
        ontology_uid: "0",
        tag_data: Some(TagData {
            num: vec![TagValue {
                val_type: "value",
                val: road.num_lanes as u32,
            }],
        }),
    });

    tags
}

/// The tags of a T-junction: `IntersectionTJunction` (BSI PAS 1883, 5.2.4.i), and the turn of
/// the path of each actor ([`turn_tag`]). A scenario gets only the most specific tags (ASAM
/// OpenLABEL 1.0.0, 8.2.1). Thus it does not get `JunctionIntersection` or `SceneryJunction`,
/// which the ontology gives as superclasses of `IntersectionTJunction`.
///
/// The path of an actor is the `path` of its path states. An actor with no path state, or with
/// a path that the junction does not have, gets no turn tag.
fn t_junction_tags(scenario: &Scenario, junction: &TJunctionSpec) -> Vec<OpenLabelTag> {
    let mut tags = vec![simple_tag("IntersectionTJunction")];
    let Ok(graph) = compile(&RoadNetwork::t_junction(
        junction.lane_width,
        junction.corner,
        junction.arm_length,
    )) else {
        return tags;
    };
    let paths: BTreeSet<&str> = scenario
        .actors
        .iter()
        .flat_map(|actor| &actor.states)
        .filter_map(|state| state.frenet.as_ref())
        .map(|frenet| frenet.path.as_str())
        .collect();
    tags.extend(
        paths
            .into_iter()
            .filter_map(|id| graph.path(id))
            .filter_map(turn_tag)
            .map(simple_tag),
    );
    tags
}

/// The turn tag of a path through an intersection. `MotionTurnLeft` is a turn that exits on a
/// road to the left of the original road, `MotionTurnRight` on a road to the right (ASAM
/// OpenLABEL 1.0.0 ontology).
///
/// The heading change of the path is the sum of curvature × length over the segments of its
/// reference line, positive to the left (counter-clockwise). A change of more than π/4 to the
/// left is a left turn, and more than π/4 to the right is a right turn. π/4 is halfway from
/// straight on (0) to the right angle of a T-junction (π/2). A path with a smaller change goes
/// straight on and gets no turn tag: the ontology has no tag for it.
fn turn_tag(path: &Path) -> Option<&'static str> {
    let heading_change: f64 = path
        .reference
        .iter()
        .map(|segment| segment.curvature * segment.length)
        .sum();
    if heading_change > FRAC_PI_4 {
        Some("MotionTurnLeft")
    } else if heading_change < -FRAC_PI_4 {
        Some("MotionTurnRight")
    } else {
        None
    }
}

/// The rate of change of the speed of an actor (m/s²): `(v · a) / |v|` in the path frame, with
/// `v = (s_dot, d_dot)` and `a = (s_ddot, d_ddot)`. ASAM OpenLABEL 1.0.0 defines
/// `MotionAccelerate` as "the road user increases their velocity" and `MotionDecelerate` as "the
/// road user decreases their velocity" (`openlabel_ontology_scenario_tags.ttl`). Both are about
/// the speed, not about one axis. A pedestrian that crosses a straight road moves in `d`, so
/// `s_ddot` is 0 for it. The rate of the speed sees this motion, and for a vehicle that drives
/// along the path (`d_dot = 0`) it is `s_ddot`. On an arc it has no centripetal part, as the
/// world acceleration has. When the speed is 0, the direction of `v` is not defined. The
/// speed can only increase then, by `|a|`. A state with no path state gives `ax`, which is
/// `s_ddot` on `road_fwd` ([`crate::scenario::model::FrenetState`]).
fn path_acceleration(state: &State) -> f64 {
    let Some(frenet) = state.frenet.as_ref() else {
        return state.cartesian.acceleration.ax;
    };
    let speed = frenet.s_dot.hypot(frenet.d_dot);
    if speed < 1e-9 {
        return frenet.s_ddot.hypot(frenet.d_ddot);
    }
    (frenet.s_dot * frenet.s_ddot + frenet.d_dot * frenet.d_ddot) / speed
}

/// Returns true if any actor has any state with a [`path_acceleration`] above the threshold.
fn has_acceleration(scenario: &Scenario) -> bool {
    scenario.actors.iter().any(|actor| {
        actor
            .states
            .iter()
            .any(|s| path_acceleration(s) > ACCELERATION_TAG_THRESHOLD)
    })
}

/// Returns true if any actor has any state with a [`path_acceleration`] below `-threshold`.
fn has_deceleration(scenario: &Scenario) -> bool {
    scenario.actors.iter().any(|actor| {
        actor
            .states
            .iter()
            .any(|s| path_acceleration(s) < -ACCELERATION_TAG_THRESHOLD)
    })
}

fn simple_tag(name: &str) -> OpenLabelTag {
    OpenLabelTag {
        tag_type: name.to_string(),
        ontology_uid: "0",
        tag_data: None,
    }
}

/// The lateral movement of each lane change of each actor, in `d` on the path of the actor.
/// `d` is positive to the left of the path (ASAM OpenDRIVE, §8.3: `t` is positive to the
/// left). Thus a positive movement is a lane change to the left, and a negative movement a lane
/// change to the right. The lane index does not give the side: on `road_fwd` a higher index is
/// on the left, on `road_bwd` it is on the right.
///
/// A lane change is a change of the lane index between two states. Its movement is the change
/// of `d` from the first state of the run of states in the old lane to the last state of the
/// run in the new lane. The two states of the step with the change are not sufficient: the
/// lane index can change while `d` stays on the line between the two lanes. A state with no
/// path state (`frenet`) gives no movement.
fn lane_change_movements(scenario: &Scenario) -> impl Iterator<Item = f64> + '_ {
    scenario.actors.iter().flat_map(|actor| {
        // Each run of states in one lane: (index of its first state, index of its last state).
        let mut runs: Vec<(usize, usize)> = Vec::new();
        for (i, state) in actor.states.iter().enumerate() {
            match runs.last_mut() {
                Some((_, last)) if actor.states[*last].lane() == state.lane() => *last = i,
                _ => runs.push((i, i)),
            }
        }
        runs.windows(2)
            .filter_map(|pair| {
                let from = actor.states[pair[0].0].frenet.as_ref()?;
                let to = actor.states[pair[1].1].frenet.as_ref()?;
                Some(to.d - from.d)
            })
            .collect::<Vec<_>>()
    })
}

/// Returns true if an actor changes to the lane on its left (see [`lane_change_movements`]).
fn has_lane_change_left(scenario: &Scenario) -> bool {
    lane_change_movements(scenario).any(|movement| movement > 0.0)
}

/// Returns true if an actor changes to the lane on its right (see [`lane_change_movements`]).
fn has_lane_change_right(scenario: &Scenario) -> bool {
    lane_change_movements(scenario).any(|movement| movement < 0.0)
}

// ---------------------------------------------------------------------------
// Objects / frames
// ---------------------------------------------------------------------------

/// Build the `objects` and `frames` sections: one object per actor (named to
/// match the `.xosc` `<ScenarioObject name="...">` for the same actor) and
/// one frame per timestep carrying each actor's position at that time, so a
/// `.ol.json` can be joined to its sibling `.xosc`/`.json` by actor name.
///
/// Frames are built defensively rather than assuming every actor has the
/// same number of states at the same times: the frame count is the max
/// state count across actors, and a frame's timestamp is read from whichever
/// actor has a state at that index first. Every current example scenario
/// advances all actors in lockstep over the same horizon (verified via
/// `tests/artifact_validation_test.rs`'s per-actor vertex-count check on the
/// `.xosc` path), so in practice every actor contributes to every frame.
fn build_objects_and_frames(
    scenario: &Scenario,
) -> (
    BTreeMap<String, OpenLabelObject>,
    BTreeMap<String, OpenLabelFrame>,
) {
    let mut objects = BTreeMap::new();
    for (idx, actor) in scenario.actors.iter().enumerate() {
        objects.insert(
            idx.to_string(),
            OpenLabelObject {
                name: actor.id.clone(),
                object_type: if actor.role == ActorRole::Pedestrian {
                    "pedestrian"
                } else {
                    "vehicle"
                },
            },
        );
    }

    let max_frames = scenario
        .actors
        .iter()
        .map(|a| a.states.len())
        .max()
        .unwrap_or(0);

    let mut frames = BTreeMap::new();
    for frame_idx in 0..max_frames {
        let mut frame_objects = BTreeMap::new();
        let mut timestamp: Option<f64> = None;
        for (idx, actor) in scenario.actors.iter().enumerate() {
            let Some(state) = actor.states.get(frame_idx) else {
                continue;
            };
            timestamp.get_or_insert(state.time);
            frame_objects.insert(
                idx.to_string(),
                OpenLabelFrameObjectEntry {
                    object_data: OpenLabelObjectData {
                        vec: vec![OpenLabelVec {
                            name: "position",
                            val: vec![state.cartesian.position.x, state.cartesian.position.y],
                        }],
                    },
                },
            );
        }
        frames.insert(
            frame_idx.to_string(),
            OpenLabelFrame {
                frame_properties: OpenLabelFrameProperties {
                    timestamp: format!("{:.6}", timestamp.unwrap_or(0.0)),
                },
                objects: frame_objects,
            },
        );
    }

    (objects, frames)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{RoadSpec, StraightRoadSpec, TJunctionSpec};
    use crate::scenario::model::{
        path_state_to_world, Acceleration, ActorTrajectory, FrenetState, Position, Scenario, State,
        ValidationInfo, Velocity,
    };

    fn make_scenario(all_satisfied: bool) -> Scenario {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("enter_lead".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: all_satisfied,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };

        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let mut npc = ActorTrajectory::new("npc".to_string(), "npc".to_string());
        npc.add_state(State::new(
            0.0,
            Position::new(70.0, 1.75),
            Velocity::new(18.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(npc);

        scenario
    }

    /// A scenario on a straight road of 3 lanes with one npc on `path`, with one state for each
    /// `(lane, d)` of `states`. The world `y` is `d` on `road_fwd` and `-d` on `road_bwd`
    /// (`FrenetState`).
    fn make_scenario_with_lane_change(path: &str, states: &[(usize, f64)]) -> Scenario {
        let sign: i8 = if path == crate::road::STRAIGHT_BWD {
            -1
        } else {
            1
        };
        let length = 300.0;
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 3,
            lane_width: 3.5,
            lane_directions: vec![i32::from(sign); 3],
            road_length: Some(length),
        });
        let mut scenario = Scenario::new("enter_lead".to_string(), 0.1, 5.0, road);
        let mut npc = ActorTrajectory::new("npc".to_string(), "npc".to_string());
        let sign = f64::from(sign);
        for (step, &(lane, d)) in (0_u32..).zip(states) {
            let s = 70.0 + 1.8 * f64::from(step);
            let x = if sign > 0.0 { s } else { length - s };
            let mut state = State::new(
                0.1 * f64::from(step),
                Position::new(x, sign * d),
                Velocity::new(sign * 18.0, 0.0),
                Acceleration::new(0.0, 0.0),
                lane,
            );
            state.frenet = Some(FrenetState {
                path: path.to_string(),
                s,
                d,
                s_dot: 18.0,
                d_dot: 0.0,
                s_ddot: 0.0,
                d_ddot: 0.0,
                heading: if sign > 0.0 {
                    0.0
                } else {
                    std::f64::consts::PI
                },
            });
            npc.add_state(state);
        }
        scenario.add_actor(npc);
        scenario
    }

    /// A `crossing_conflict` scenario on the T-junction of the examples (lane width 3.5 m, corner
    /// 2 m, arms of 50 m), with an ego on `ego_path` and an npc on `npc_path`. Each actor drives
    /// at a constant 10 m/s on the centre of its path (`s_ddot = 0`). The junction area starts at
    /// `s = 50` on each path. Each actor has a state before it (`s = 45`), in it (`s = 53`) and
    /// after it (`s = 70`). The world state is the map of the path state. Thus on an arc the world
    /// acceleration is the centripetal acceleration `v²/r`, and `ax` is not 0.
    fn make_junction_scenario(ego_path: &str, npc_path: &str) -> Scenario {
        let road = RoadSpec::TJunction(TJunctionSpec {
            lane_width: 3.5,
            corner: 2.0,
            arm_length: 50.0,
        });
        let mut scenario = Scenario::new("crossing_conflict".to_string(), 0.1, 5.0, road);
        for (id, path) in [("ego", ego_path), ("npc", npc_path)] {
            let mut actor = ActorTrajectory::new(id.to_string(), id.to_string());
            for s in [45.0, 53.0, 70.0] {
                let mut frenet = FrenetState {
                    path: path.to_string(),
                    s,
                    d: 0.0,
                    s_dot: 10.0,
                    d_dot: 0.0,
                    s_ddot: 0.0,
                    d_ddot: 0.0,
                    heading: 0.0,
                };
                let (position, velocity, acceleration) =
                    path_state_to_world(&scenario, &frenet).expect("a path of the T-junction");
                frenet.heading = velocity.vy.atan2(velocity.vx);
                let time = (s - 45.0) / 10.0;
                let mut state = State::new(time, position, velocity, acceleration, 0);
                state.frenet = Some(frenet);
                actor.add_state(state);
            }
            scenario.add_actor(actor);
        }
        scenario
    }

    #[test]
    fn test_export_produces_valid_json() {
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).expect("export should succeed");
        let parsed: serde_json::Value = serde_json::from_str(&result).expect("must be valid JSON");

        assert_eq!(parsed["openlabel"]["metadata"]["schema_version"], "1.0.0");
        assert!(
            parsed["openlabel"]["metadata"]["scenario_weaver"]["scenario_id"]
                .as_str()
                .unwrap()
                .starts_with("SW-")
        );
    }

    #[test]
    fn test_creator_has_no_fabricated_year() {
        // M14: `creator` used to be a hardcoded literal with a baked-in
        // calendar year. It must now be derived from the crate version instead.
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let creator = parsed["openlabel"]["metadata"]["scenario_weaver"]["creator"]
            .as_str()
            .unwrap();
        assert_eq!(
            creator,
            format!("ScenarioWeaver-{}", env!("CARGO_PKG_VERSION"))
        );
    }

    #[test]
    fn test_no_duplicated_name_description_fields() {
        // M14: `Name`/`Description` used to duplicate `ScenarioId`/`comment`.
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let metadata = parsed["openlabel"]["metadata"].as_object().unwrap();
        assert!(!metadata.contains_key("Name"));
        assert!(!metadata.contains_key("Description"));
        assert!(!metadata.contains_key("Image"));
        assert!(!metadata.contains_key("ScenarioDatabase"));
        // No non-schema PascalCase keys sitting directly under metadata any
        // more; everything project-specific is namespaced under
        // `scenario_weaver`.
        for key in metadata.keys() {
            assert!(
                key.chars().next().is_none_or(|c| !c.is_uppercase()),
                "metadata key '{key}' is not snake_case"
            );
        }
    }

    #[test]
    fn test_ontologies_section_present() {
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();

        assert_eq!(
            parsed["openlabel"]["ontologies"]["0"]["uri"],
            // ASAM OpenLABEL 1.0.0, section 8.2.1: the URI of the ontology file.
            "https://openlabel.asam.net/V1-0-0/ontologies/openlabel_ontology_scenario_tags.ttl"
        );
    }

    #[test]
    fn test_ontology_tags_always_present() {
        // make_scenario: 2-lane unidirectional [1,1] with ego + npc actors
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();

        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();

        // ego actor present → VehicleCar and HumanDriver
        assert!(types.contains(&"VehicleCar"));
        assert!(types.contains(&"HumanDriver"));
        assert!(types.contains(&"MotionCutIn"));
        assert!(types.contains(&"LaneSpecificationLaneCount"));
        // old invented tags must be gone
        assert!(!types.contains(&"highway"));
        assert!(!types.contains(&"ego_vehicle"));
        assert!(!types.contains(&"npc_vehicle"));
    }

    #[test]
    fn test_motion_tag_follows_scenario_type() {
        for (scenario_type, expected) in [
            ("enter_lead", "MotionCutIn"),
            ("exit_lead", "MotionCutOut"),
            ("pass", "MotionOvertake"),
            ("longitudinal", "MotionDrive"),
        ] {
            let mut scenario = make_scenario(true);
            scenario.scenario_type = scenario_type.to_string();
            let result = export_to_openlabel(&scenario).unwrap();
            let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
            let tags = parsed["openlabel"]["tags"].as_object().unwrap();
            assert!(
                tags.contains_key(expected),
                "{scenario_type} must carry {expected}"
            );
        }
    }

    #[test]
    fn test_road_type_heuristic_removed() {
        // A RoadType* lane-count heuristic would ship a guess under the
        // ontology URI. No RoadType* tag is emitted at all, for any lane
        // configuration, until a real `road_class` field exists.
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 4,
            lane_width: 3.5,
            lane_directions: vec![1, 1, 1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(!types.contains(&"RoadTypeMotorway"));
        assert!(!types.contains(&"RoadTypeDistributor"));
        assert!(!types.contains(&"RoadTypeMinor"));
    }

    #[test]
    fn test_pedestrian_crossing_tag() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("pedestrian_crossing".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(types.contains(&"SpecialStructurePedestrianCrossing"));
    }

    #[test]
    fn test_travel_direction_tags_unidirectional() {
        // All +1 lanes → TravelDirectionRight only
        let scenario = make_scenario(true); // uses [1, 1]
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(types.contains(&"TravelDirectionRight"));
        assert!(!types.contains(&"TravelDirectionLeft"));
        // OpenLABEL 1.0.0 §8.2.1: only the most specific tag. The ontology
        // makes TravelDirectionRight a subclass of this parent (ttl :564-573).
        assert!(!types.contains(&"LaneSpecificationTravelDirection"));
    }

    #[test]
    fn test_travel_direction_tags_bidirectional() {
        // Mixed [1,1,-1,-1]: neither TravelDirectionRight nor
        // TravelDirectionLeft, since a bidirectional road has no single
        // travel direction to report. Emitting both would convey nothing.
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 4,
            lane_width: 3.5,
            lane_directions: vec![1, 1, -1, -1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(!types.contains(&"TravelDirectionRight"));
        assert!(!types.contains(&"TravelDirectionLeft"));
        assert!(!types.contains(&"LaneSpecificationTravelDirection"));
    }

    #[test]
    fn test_motion_accelerate_decelerate() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };

        // Actor with ax > 0.5 (accelerating)
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(1.5, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        // Actor with ax < -0.5 (decelerating)
        let mut npc = ActorTrajectory::new("npc".to_string(), "npc".to_string());
        npc.add_state(State::new(
            0.0,
            Position::new(70.0, 1.75),
            Velocity::new(18.0, 0.0),
            Acceleration::new(-2.0, 0.0),
            0,
        ));
        scenario.add_actor(npc);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(
            types.contains(&"MotionAccelerate"),
            "expected MotionAccelerate for ax=1.5"
        );
        assert!(
            types.contains(&"MotionDecelerate"),
            "expected MotionDecelerate for ax=-2.0"
        );
    }

    /// A pedestrian that crosses a straight road moves in `d`: `s_dot = 0` and `s_ddot = 0`. The
    /// speed rate is `d_ddot` when `d_dot > 0`. The expected tags come from the ontology
    /// (`MotionAccelerate`: the speed increases, `MotionDecelerate`: it decreases) and the
    /// exporter threshold of 0.5 m/s² (the ontology gives no threshold).
    ///
    /// Each row is `(d_dot, d_ddot)` of one state: walking at 1.0 m/s and speeding up at
    /// 1.0 m/s² (speed rate 1.0), walking at 2.0 m/s and slowing down at 1.0 m/s² (-1.0),
    /// walking at -1.0 m/s (towards the right) and speeding up (`d_ddot = -1.0`, rate 1.0), and
    /// a steady 1.4 m/s (rate 0).
    #[test]
    fn test_crossing_pedestrian_tags_follow_the_rate_of_the_speed() {
        let rows: [((f64, f64), bool, bool); 4] = [
            ((1.0, 1.0), true, false),
            ((2.0, -1.0), false, true),
            ((-1.0, -1.0), true, false),
            ((1.4, 0.0), false, false),
        ];
        for ((d_dot, d_ddot), accelerate, decelerate) in rows {
            let road = RoadSpec::Straight(StraightRoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, 1],
                road_length: Some(300.0),
            });
            let mut scenario = Scenario::new("pedestrian_crossing".to_string(), 0.1, 5.0, road);
            let mut ped = ActorTrajectory::new("ped".to_string(), "ped".to_string());
            let mut state = State::new(
                0.0,
                Position::new(50.0, 1.0),
                Velocity::new(0.0, d_dot),
                Acceleration::new(0.0, d_ddot),
                0,
            );
            state.frenet = Some(FrenetState {
                path: crate::road::STRAIGHT_FWD.to_string(),
                s: 50.0,
                d: 1.0,
                s_dot: 0.0,
                d_dot,
                s_ddot: 0.0,
                d_ddot,
                heading: std::f64::consts::FRAC_PI_2,
            });
            ped.add_state(state);
            scenario.add_actor(ped);

            let parsed: serde_json::Value =
                serde_json::from_str(&export_to_openlabel(&scenario).unwrap()).unwrap();
            let tags = parsed["openlabel"]["tags"].as_object().unwrap();
            let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
            assert_eq!(
                types.contains(&"MotionAccelerate"),
                accelerate,
                "MotionAccelerate for d_dot={d_dot}, d_ddot={d_ddot}"
            );
            assert_eq!(
                types.contains(&"MotionDecelerate"),
                decelerate,
                "MotionDecelerate for d_dot={d_dot}, d_ddot={d_ddot}"
            );
        }
    }

    #[test]
    fn test_no_vehicle_car_for_pedestrian_only() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("pedestrian_crossing".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };

        let mut ped = ActorTrajectory::new("ped".to_string(), "pedestrian".to_string());
        ped.add_state(State::new(
            0.0,
            Position::new(30.0, 0.0),
            Velocity::new(1.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(ped);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(
            !types.contains(&"VehicleCar"),
            "VehicleCar must not appear in pedestrian-only scenario"
        );
        assert!(types.contains(&"HumanPedestrian"));
    }

    #[test]
    fn test_lane_count_tag_data() {
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();

        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let lane_tag = tags
            .values()
            .find(|t| t["type"] == "LaneSpecificationLaneCount")
            .expect("LaneSpecificationLaneCount tag must exist");

        assert_eq!(lane_tag["tag_data"]["num"][0]["val"], 2);
        assert_eq!(lane_tag["tag_data"]["num"][0]["type"], "value");
    }

    #[test]
    fn test_no_safety_critical_tag() {
        // safety_critical is not an ontology term; must never appear
        let scenario = make_scenario(false);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();

        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(!types.contains(&"safety_critical"));
    }

    /// The side of the lane-change tag is the physical side: the sign of the movement in `d` on
    /// the path of the actor, positive to the left (ASAM OpenDRIVE, §8.3). On `road_fwd` the
    /// left is `+y`, on `road_bwd` it is `-y`. Thus a higher lane index is a change to the left
    /// on `road_fwd` and a change to the right on `road_bwd`.
    #[test]
    fn test_lane_change_tag_is_the_side_on_the_path_of_the_actor() {
        type Row<'a> = (&'a str, &'a str, &'a [(usize, f64)], (bool, bool));
        // (case, path, (lane, d) of each state, (MotionLaneChangeLeft, MotionLaneChangeRight))
        let rows: [Row<'_>; 5] = [
            (
                "road_fwd, to +y",
                "road_fwd",
                &[(0, 1.75), (1, 5.25)],
                (true, false),
            ),
            (
                "road_fwd, to -y",
                "road_fwd",
                &[(1, 5.25), (0, 1.75)],
                (false, true),
            ),
            (
                "road_bwd, to +y",
                "road_bwd",
                &[(0, -1.75), (1, -5.25)],
                (false, true),
            ),
            (
                "road_bwd, to -y",
                "road_bwd",
                &[(1, -5.25), (0, -1.75)],
                (true, false),
            ),
            // The lane index changes from step 1 to step 2 while `d` stays on the lane line.
            (
                "road_fwd, to +y, index changes on the lane line",
                "road_fwd",
                &[(0, 1.75), (0, 3.5), (1, 3.5), (1, 5.25)],
                (true, false),
            ),
        ];
        for (case, path, states, expected) in rows {
            let scenario = make_scenario_with_lane_change(path, states);
            let result = export_to_openlabel(&scenario).unwrap();
            let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
            let tags = parsed["openlabel"]["tags"].as_object().unwrap();
            let has = |tag: &str| tags.values().any(|t| t["type"] == tag);
            assert_eq!(
                (has("MotionLaneChangeLeft"), has("MotionLaneChangeRight")),
                expected,
                "{case}"
            );
        }
    }

    /// The tags of a T-junction, from the ASAM OpenLABEL 1.0.0 scenario tag ontology
    /// (`openlabel_ontology_scenario_tags.ttl`): `IntersectionTJunction` for the road, the turn
    /// of the path of each actor, and the tags that do not depend on the road. A scenario gets
    /// only the most specific tags (OpenLABEL 1.0.0, 8.2.1), thus not `JunctionIntersection` or
    /// `SceneryJunction`.
    ///
    /// `MotionTurnLeft` is a turn at an intersection that exits on a road to the left of the
    /// original road. `MotionTurnRight` exits on a road to the right. The main road of the
    /// T-junction goes from south to north, and the stem comes from the west (`TJunctionSpec`):
    /// - `left_turn`: in from the stem to the east, out to the north, on the left.
    /// - `right_turn`: in from the stem to the east, out to the south, on the right.
    /// - `south_left`: in from the south to the north, out to the west, on the left.
    /// - `north_right`: in from the north to the south, out to the west, on the right.
    /// - `straight_nb`, `straight_sb`: out on the road opposite the road in. The ontology has no
    ///   tag for this, and `MotionDrive` is the motion.
    ///
    /// The speed of each actor is constant. Thus no actor increases or decreases its speed, and
    /// the scenario has no `MotionAccelerate` or `MotionDecelerate`, also with the centripetal
    /// acceleration on an arc.
    #[test]
    fn test_t_junction_tags_are_the_junction_and_the_turn_of_each_path() {
        type Row<'a> = (&'a str, &'a str, &'a [&'a str]);
        // (path of the ego, path of the npc, turn tags)
        let rows: [Row<'_>; 4] = [
            ("left_turn", "straight_sb", &["MotionTurnLeft"]),
            ("right_turn", "straight_sb", &["MotionTurnRight"]),
            ("straight_nb", "straight_sb", &[]),
            (
                "south_left",
                "north_right",
                &["MotionTurnLeft", "MotionTurnRight"],
            ),
        ];
        for (ego_path, npc_path, turns) in rows {
            let scenario = make_junction_scenario(ego_path, npc_path);
            let result = export_to_openlabel(&scenario).unwrap();
            let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
            let tags = parsed["openlabel"]["tags"].as_object().unwrap();
            let types: std::collections::BTreeSet<&str> =
                tags.values().map(|t| t["type"].as_str().unwrap()).collect();
            // `crossing_conflict`: `MotionDrive`. A vehicle: `VehicleCar`. An ego: `HumanDriver`.
            let mut expected = std::collections::BTreeSet::from([
                "HumanDriver",
                "IntersectionTJunction",
                "MotionDrive",
                "VehicleCar",
            ]);
            expected.extend(turns);
            assert_eq!(types, expected, "ego on {ego_path}, npc on {npc_path}");
        }
    }

    #[test]
    fn test_empty_lane_directions() {
        // lane_directions: vec![] → no RoadType*, no TravelDirectionRight/Left, no panic
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 0,
            lane_width: 3.5,
            lane_directions: vec![],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(50.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(ego);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(
            !types.contains(&"RoadTypeMinor")
                && !types.contains(&"RoadTypeMotorway")
                && !types.contains(&"RoadTypeDistributor"),
            "no RoadType* tag must appear (road-type heuristic removed)"
        );
        assert!(
            !types.contains(&"TravelDirectionRight"),
            "TravelDirectionRight must not appear for empty lane_directions"
        );
        assert!(
            !types.contains(&"TravelDirectionLeft"),
            "TravelDirectionLeft must not appear for empty lane_directions"
        );
        assert!(
            !types.contains(&"LaneSpecificationTravelDirection"),
            "LaneSpecificationTravelDirection must not appear for empty lane_directions"
        );
    }

    #[test]
    fn test_pedestrian_scenario_motion_tag() {
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("pedestrian_crossing".to_string(), 0.1, 5.0, road);
        scenario.validation = ValidationInfo {
            min_ttc: Some(3.0),
            min_distance: Some(10.0),
            all_constraints_satisfied: true,
            safety_violations: vec![],
            violations: vec![],
            max_acceleration: 2.0,
            max_deceleration: -3.0,
            acceleration_violations: vec![],
            pet: vec![],
        };
        let mut ped = ActorTrajectory::new("ped".to_string(), "pedestrian".to_string());
        ped.add_state(State::new(
            0.0,
            Position::new(30.0, 0.0),
            Velocity::new(1.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(ped);

        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        let types: Vec<&str> = tags.values().map(|t| t["type"].as_str().unwrap()).collect();
        assert!(
            types.contains(&"MotionWalk"),
            "expected MotionWalk for pedestrian_crossing scenario"
        );
        assert!(
            !types.contains(&"MotionDrive"),
            "MotionDrive must not appear for pedestrian scenario"
        );
    }

    #[test]
    fn test_tag_keys_are_type_strings() {
        // Tag map keys must be the tag type string, not positional integers
        let scenario = make_scenario(true);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let tags = parsed["openlabel"]["tags"].as_object().unwrap();
        // Keys should be type strings like "MotionCutIn", not "0", "1", "2"
        assert!(
            tags.contains_key("MotionCutIn"),
            "expected key 'MotionCutIn' in tags map"
        );
        assert!(
            tags.contains_key("LaneSpecificationLaneCount"),
            "expected key 'LaneSpecificationLaneCount' in tags map"
        );
        assert!(
            !tags.contains_key("0"),
            "positional integer keys must not appear"
        );
    }

    #[test]
    fn test_objects_present_and_named_after_actor_ids() {
        // One object per actor, named after the
        // actor's `id` — the same string the `.xosc` exporter uses as its
        // `<ScenarioObject name="...">` (see xosc_exporter.rs's
        // `add_vehicle`/`add_pedestrian` calls, both keyed on `actor.id`).
        let scenario = make_scenario(true); // "ego" + "npc"
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let objects = parsed["openlabel"]["objects"].as_object().unwrap();
        assert_eq!(objects.len(), 2);
        let names: std::collections::BTreeSet<&str> = objects
            .values()
            .map(|o| o["name"].as_str().unwrap())
            .collect();
        assert_eq!(
            names,
            std::collections::BTreeSet::from(["ego", "npc"]),
            "object names must match actor ids exactly"
        );
    }

    #[test]
    fn test_frames_carry_per_timestep_positions() {
        let scenario = make_scenario_with_lane_change("road_fwd", &[(0, 1.75), (1, 3.5)]);
        let result = export_to_openlabel(&scenario).unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&result).unwrap();
        let frames = parsed["openlabel"]["frames"].as_object().unwrap();
        assert_eq!(frames.len(), 2, "expected one frame per timestep");

        let frame0 = &frames["0"];
        assert_eq!(frame0["frame_properties"]["timestamp"], "0.000000");
        let obj0 = frame0["objects"].as_object().unwrap();
        assert_eq!(obj0.len(), 1);
        let (_, entry) = obj0.iter().next().unwrap();
        let pos = entry["object_data"]["vec"][0]["val"].as_array().unwrap();
        assert_eq!(pos[0].as_f64().unwrap(), 70.0);
        assert_eq!(pos[1].as_f64().unwrap(), 1.75);

        let frame1 = &frames["1"];
        assert_eq!(frame1["frame_properties"]["timestamp"], "0.100000");
        let obj1 = frame1["objects"].as_object().unwrap();
        let (_, entry1) = obj1.iter().next().unwrap();
        let pos1 = entry1["object_data"]["vec"][0]["val"].as_array().unwrap();
        assert_eq!(pos1[0].as_f64().unwrap(), 71.8);
        assert_eq!(pos1[1].as_f64().unwrap(), 3.5);
    }
}
