//! OpenSCENARIO (.xosc) export functionality
//!
//! Converts internal Scenario data structures to OpenSCENARIO XML format
//! with complete trajectory-based actions using openscenario-rs builders.

use crate::dsl::types::{ActorRole, RoadSpec, StraightRoadSpec};
use crate::error::Result;
use crate::road::{compile, LaneGraph, RoadNetwork as LaneRoadNetwork};
use crate::scenario::lane_ids::{lane_index_to_xodr_id, XodrMap, XODR_ROAD_ID};
use crate::scenario::model::{ActorTrajectory, Scenario, State};
use crate::scenario::visualization_common::vehicle_heading;
use crate::scenario::xodr_exporter::compute_road_geometry;
use openscenario_rs::builder::actions::trajectory::TrajectoryBuilder;
use openscenario_rs::builder::init::InitActionBuilder;
use openscenario_rs::builder::StoryboardBuilder;
use openscenario_rs::types::basic::{Double, OSString, Value};
use openscenario_rs::types::catalogs::locations::CatalogLocations;
use openscenario_rs::types::entities::EntityObjectChoice;
use openscenario_rs::types::enums::ReferenceContext;
use openscenario_rs::types::geometry::Center;
use openscenario_rs::types::positions::{LanePosition, Orientation, Position};
use openscenario_rs::types::road::RoadNetwork;
use openscenario_rs::ScenarioBuilder;

/// The OpenSCENARIO revision this project targets, declared explicitly.
/// `1.3` is what `ScenarioBuilder::with_header` already
/// defaults to; calling `with_revision` makes that a deliberate choice
/// instead of an accident of the dependency's default, and gives future
/// changes to that default nothing to silently break.
const OSC_REV_MAJOR: u16 = 1;
const OSC_REV_MINOR: u16 = 3;

/// Export a scenario to OpenSCENARIO XML format
///
/// Generates a complete OpenSCENARIO file with:
/// - File header with scenario metadata
/// - Vehicle entities for all actors
/// - Init actions setting initial positions and velocities
/// - Storyboard with trajectory following actions for all actors
pub fn export_to_xosc(scenario: &Scenario) -> Result<String> {
    export_to_xosc_impl(scenario, None)
}

/// Export a scenario to OpenSCENARIO XML format with an OpenDRIVE road reference
///
/// Same as [`export_to_xosc`] but embeds a `<RoadNetwork><LogicFile>` reference to
/// the given OpenDRIVE file path.  Use a relative path (e.g. `"scenario.xodr"`) so
/// the .xosc and .xodr files can be moved together without breaking the reference.
pub fn export_to_xosc_with_road_file(scenario: &Scenario, xodr_path: &str) -> Result<String> {
    export_to_xosc_impl(scenario, Some(xodr_path))
}

fn export_to_xosc_impl(scenario: &Scenario, road_file: Option<&str>) -> Result<String> {
    let frame = RoadFrame::new(scenario)?;
    // Build scenario description for the header
    let description = build_scenario_description(scenario);

    // Create basic scenario structure with entities
    let header_builder = ScenarioBuilder::new()
        .with_header(&description, "ScenarioWeaver")
        .with_revision(OSC_REV_MAJOR, OSC_REV_MINOR);

    let header_builder = if let Some(path) = road_file {
        header_builder.with_road_file(path)
    } else {
        header_builder.with_road_network(RoadNetwork::default())
    };

    let header_builder = header_builder.with_catalog_locations(CatalogLocations::default());

    let mut builder = header_builder.with_entities();

    // Add entities for each actor
    // The size is explicit, so a change of the preset of the dependency cannot change the file.
    for actor in &scenario.actors {
        let size = actor.dimensions;
        if actor.role == ActorRole::Pedestrian {
            builder = builder.add_pedestrian(&actor.id, |ped| {
                ped.pedestrian()
                    .with_dimensions(size.length, size.width, size.height)
            });
        } else {
            builder = builder.add_vehicle(&actor.id, |vehicle| {
                vehicle
                    .car()
                    .with_dimensions(size.length, size.width, size.height)
            });
        }
    }

    // Build storyboard with init actions and trajectories
    let mut storyboard_builder = StoryboardBuilder::new(builder);

    // Add init actions for all actors (position + speed)
    let init_actions = build_init_actions(scenario, &frame)?;
    storyboard_builder = storyboard_builder.with_init_actions(init_actions);

    let mut story_builder = storyboard_builder.add_story_simple("main_story");

    // For each actor, create a separate Act with trajectory action
    // This avoids the library limitation where all maneuvers in an Act
    // are placed in the same ManeuverGroup, which causes esmini conflicts
    for actor in &scenario.actors {
        // Build trajectory from actor states
        let trajectory = build_trajectory(actor, &frame)?;

        // Create a separate act for this actor
        let act_name = format!("{}_trajectory_act", actor.id);
        let mut act = story_builder.create_act(&act_name);

        // Create maneuver for this actor
        let maneuver_name = format!("{}_maneuver", actor.id);
        let mut maneuver = act.create_maneuver(&maneuver_name, &actor.id);

        // Create follow trajectory action
        let trajectory_action = maneuver
            .create_follow_trajectory_action()
            .with_trajectory(trajectory)
            .following_mode_follow();

        // Attach action to maneuver (detached pattern)
        trajectory_action
            .attach_to_detached(&mut maneuver)
            .map_err(|e| {
                crate::error::ScenarioGenError::XoscExport(format!(
                    "Failed to attach trajectory action: {}",
                    e
                ))
            })?;

        // Attach maneuver to act
        maneuver.attach_to_detached(&mut act).map_err(|e| {
            crate::error::ScenarioGenError::XoscExport(format!(
                "Failed to attach maneuver to act: {}",
                e
            ))
        })?;

        // Attach act to story
        act.attach_to(&mut story_builder).map_err(|e| {
            crate::error::ScenarioGenError::XoscExport(format!(
                "Failed to attach act to story: {}",
                e
            ))
        })?;
    }

    // Finish the story to add it to the storyboard
    story_builder.finish().map_err(|e| {
        crate::error::ScenarioGenError::XoscExport(format!("Failed to finish story: {}", e))
    })?;

    // Add stop trigger based on scenario duration
    let storyboard_builder = storyboard_builder
        .stop_after_time(scenario.duration)
        .map_err(|e| {
            crate::error::ScenarioGenError::XoscExport(format!("Failed to add stop trigger: {}", e))
        })?;

    // Build the final scenario
    let openscenario = storyboard_builder.finish().build().map_err(|e| {
        crate::error::ScenarioGenError::XoscExport(format!(
            "Failed to build OpenSCENARIO structure: {}",
            e
        ))
    })?;

    // The solver position is the centre of the body, and `BoundingBox/Center` is relative to the
    // reference point of the entity (ASAM OpenSCENARIO 1.x). The builder of openscenario-rs
    // 0.6.0 has no setter for the centre, and its `car()` preset keeps `x = 1.4`. The centre is
    // thus set on the typed structure, before the serialisation.
    let mut openscenario = openscenario;
    if let Some(entities) = openscenario.entities.as_mut() {
        for object in &mut entities.scenario_objects {
            let bounding_box = match &mut object.entity {
                EntityObjectChoice::Vehicle(vehicle) => Some(&mut vehicle.bounding_box),
                EntityObjectChoice::Pedestrian(pedestrian) => Some(&mut pedestrian.bounding_box),
                _ => None,
            };
            if let Some(bounding_box) = bounding_box {
                let height = bounding_box.dimensions.height.as_literal().copied();
                if let Some(height) = height {
                    bounding_box.center = Center::new(0.0, 0.0, height / 2.0);
                }
            }
        }
    }

    // Serialize to XML string
    let xml = openscenario_rs::serialize_to_string(&openscenario).map_err(|e| {
        crate::error::ScenarioGenError::XoscExport(format!("XML serialization failed: {}", e))
    })?;

    Ok(xml)
}

/// Build a trajectory from an actor's state sequence
///
/// Each vertex is a `LanePosition` referencing the same lane id the
/// companion `.xodr` uses for this physical lane, rather than a
/// bare `WorldPosition` that shares no identifier with the road network.
fn build_trajectory(
    actor: &ActorTrajectory,
    frame: &RoadFrame,
) -> Result<openscenario_rs::types::actions::movement::Trajectory> {
    let mut polyline_builder = TrajectoryBuilder::new()
        .name(&format!("{}_trajectory", actor.id))
        .closed(false)
        .polyline();

    // Add vertex for each state
    for state in &actor.states {
        let position = frame.position(state)?;

        polyline_builder = polyline_builder
            .add_vertex()
            .time(state.time)
            .position(position)
            .finish()
            .map_err(|e| {
                crate::error::ScenarioGenError::XoscExport(format!(
                    "Failed to add trajectory vertex: {}",
                    e
                ))
            })?;
    }

    // Finish polyline and build trajectory
    let trajectory = polyline_builder
        .finish()
        .map_err(|e| {
            crate::error::ScenarioGenError::XoscExport(format!("Failed to build trajectory: {}", e))
        })?
        .build()
        .map_err(|e| {
            crate::error::ScenarioGenError::XoscExport(format!("Failed to build trajectory: {}", e))
        })?;

    Ok(trajectory)
}

/// Build a `LanePosition` for the given world coordinates, referencing the
/// lane id `lane_index_to_xodr_id` derives for the same physical lane in the
/// companion `.xodr`. Heading is carried via `<Orientation h="…">`
/// since `LanePosition` (unlike `WorldPosition`) has no direct heading
/// attribute.
///
/// `s` is the actor's world `x` relative to the exported road's own start:
/// `xodr_exporter::compute_road_geometry` does not always put that start at
/// `x=0` -- a backward-direction actor reaching `x<0` pulls it back to cover
/// that excursion -- so `s` here is `x - road_start_x`, the same offset the
/// `.xodr` file's `s=0` sits at. `road_start_x` is `.0` of that same
/// `compute_road_geometry` call, computed once in `export_to_xosc_impl` and
/// threaded down here, so this file cannot silently disagree with the
/// `.xodr` it is meant to reference.
///
/// `z` is never emitted: the exported road never carries an elevation
/// profile (`xodr_exporter::export_to_xodr` always sets
/// `elevation_profile: None`), so there is no elevation to encode.
///
/// Infallible: every `LanePosition` field is built directly from its
/// arguments rather than through a validating builder (see the comment
/// inside), so there is nothing here that can fail.
fn lane_position(
    road: &StraightRoadSpec,
    lane: usize,
    x: f64,
    y: f64,
    heading: f64,
    road_start_x: f64,
) -> Position {
    let xodr_lane_id = lane_index_to_xodr_id(road, lane);
    let lane_center = lane as f64 * road.lane_width + road.lane_width / 2.0;
    let offset = y - lane_center;

    // Built directly rather than via `LanePositionBuilder`: every field is
    // already known here, and the builder has no orientation setter (it
    // always hardcodes `orientation: None`), so going through it would just
    // mean mutating the result afterward -- which is no longer possible
    // since `Position` only exposes `lane_position()` as a read accessor.
    let lane_position = LanePosition {
        road_id: OSString::literal(XODR_ROAD_ID.to_string()),
        lane_id: OSString::literal(xodr_lane_id.to_string()),
        s: Double::literal(x - road_start_x),
        offset: Some(Double::literal(offset)),
        orientation: Some(Orientation {
            h: Some(Double::literal(heading)),
            p: None,
            r: None,
            reference_context: Some(Value::Literal(ReferenceContext::Absolute)),
        }),
    };

    Position::lane(lane_position)
}

/// How a state becomes a `LanePosition`, for each road form.
enum RoadFrame {
    /// The straight road: the lane index and the world `(x, y)` of the state. `start_x` is the
    /// world `x` of the start of the XODR road.
    Straight {
        road: StraightRoadSpec,
        start_x: f64,
    },
    /// The T-junction: the path frame of the state and the map from its lane to the XODR.
    Junction { map: XodrMap, graph: LaneGraph },
}

impl RoadFrame {
    fn new(scenario: &Scenario) -> Result<Self> {
        let xosc_error = |e: crate::road::RoadError| {
            crate::error::ScenarioGenError::XoscExport(format!("road: {e}"))
        };
        match &scenario.road {
            RoadSpec::Straight(road) => Ok(RoadFrame::Straight {
                road: road.clone(),
                // The `.xodr`'s `s=0` is not always world `x=0` -- the road's start is
                // pulled back to cover a backward-direction actor's negative `x`. Every
                // `LanePosition` must subtract this same offset so its `s` means the same
                // physical point the companion `.xodr` does.
                start_x: compute_road_geometry(scenario).0,
            }),
            RoadSpec::TJunction(junction) => Ok(RoadFrame::Junction {
                map: XodrMap::new(scenario).map_err(xosc_error)?,
                graph: compile(&LaneRoadNetwork::t_junction(
                    junction.lane_width,
                    junction.corner,
                    junction.arm_length,
                ))
                .map_err(xosc_error)?,
            }),
        }
    }

    /// The `LanePosition` of `state`.
    fn position(&self, state: &State) -> Result<Position> {
        match self {
            RoadFrame::Straight { road, start_x } => Ok(lane_position(
                road,
                state.cartesian.lane,
                state.position().x,
                state.position().y,
                vehicle_heading(state),
                *start_x,
            )),
            RoadFrame::Junction { map, graph } => junction_lane_position(map, graph, state),
        }
    }
}

/// The `LanePosition` of a state on a junction path (D2 b).
///
/// The state is at `(s, d)` on its path (`State.frenet`). The lane of the path at `s` gives
/// the road and the lane id of the XODR (`XodrMap::lane_position`), and the offset is `d`
/// from the centre of the lane band. The heading is the heading of the path frame.
///
/// At the join of two lanes, the lane that ends there takes the point, except at the end of
/// the path.
fn junction_lane_position(map: &XodrMap, graph: &LaneGraph, state: &State) -> Result<Position> {
    let error = |what: String| crate::error::ScenarioGenError::XoscExport(what);
    let frenet = state
        .frenet
        .as_ref()
        .ok_or_else(|| error(format!("the state at t = {} has no path frame", state.time)))?;
    let path = graph
        .path(&frenet.path)
        .ok_or_else(|| error(format!("the road has no path `{}`", frenet.path)))?;
    let band = path
        .lanes
        .iter()
        .find(|band| frenet.s <= band.s.hi)
        .or(path.lanes.last())
        .ok_or_else(|| error(format!("the path `{}` has no lane", frenet.path)))?;
    let at = map
        .lane_position(&band.lane, frenet.s - band.s.lo)
        .ok_or_else(|| error(format!("the XODR has no lane `{}`", band.lane)))?;
    let centre = f64::midpoint(band.d.lo, band.d.hi);

    Ok(Position::lane(LanePosition {
        road_id: OSString::literal(at.road_id),
        lane_id: OSString::literal(at.lane_id.to_string()),
        s: Double::literal(at.s),
        offset: Some(Double::literal(frenet.d - centre)),
        orientation: Some(Orientation {
            h: Some(Double::literal(frenet.heading)),
            p: None,
            r: None,
            reference_context: Some(Value::Literal(ReferenceContext::Absolute)),
        }),
    }))
}

/// Build a detailed scenario description with trajectory summary
///
/// Embeds key scenario information in the description field including:
/// - Scenario type and ID
/// - Time parameters
/// - Actor count and roles
/// - Trajectory summary (initial/final positions and speeds)
fn build_scenario_description(scenario: &Scenario) -> String {
    let desc = format!(
        "Scenario: {} (ID: {})\nType: {}\nDuration: {}s, Time step: {}s",
        scenario.scenario_id,
        scenario.scenario_id,
        scenario.scenario_type,
        scenario.duration,
        scenario.time_step,
    );

    desc
}

/// Build init actions for all actors (position + speed)
///
/// Creates Init section with Private actions for each actor:
/// - TeleportAction: Sets initial world position
/// - SpeedAction: Sets initial speed from velocity magnitude
fn build_init_actions(
    scenario: &Scenario,
    frame: &RoadFrame,
) -> Result<openscenario_rs::types::scenario::init::Init> {
    let mut init_builder = InitActionBuilder::new();

    for actor in &scenario.actors {
        // Get initial state
        let initial_state = actor.states.first().ok_or_else(|| {
            crate::error::ScenarioGenError::XoscExport(format!("Actor {} has no states", actor.id))
        })?;

        // Calculate speed from velocity magnitude
        let speed = initial_state.velocity().speed();

        // Lane-referenced initial position, matching the
        // trajectory vertices below so the whole file is self-consistent.
        let position = frame.position(initial_state)?;

        // Add speed action first, then teleport (to match reference format)
        init_builder = init_builder
            .add_speed_action(&actor.id, speed)
            .add_teleport_action(&actor.id, position);
    }

    init_builder.build().map_err(|e| {
        crate::error::ScenarioGenError::XoscExport(format!("Failed to build init actions: {}", e))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::model::{Acceleration, ActorTrajectory, Position, Velocity};

    /// The values of the attribute `attr` of each element `element` of `xml`, in document order.
    fn attribute_values(xml: &str, element: &str, attr: &str) -> Vec<f64> {
        let mut reader = quick_xml::Reader::from_str(xml);
        let mut values = Vec::new();
        loop {
            match reader.read_event().expect("the xosc is well-formed XML") {
                quick_xml::events::Event::Eof => break,
                quick_xml::events::Event::Start(e) | quick_xml::events::Event::Empty(e)
                    if e.name().as_ref() == element =>
                {
                    let value = e
                        .attributes()
                        .map(|a| a.expect("a well-formed attribute"))
                        .find(|a| a.key.as_ref() == attr)
                        .map(|a| a.value.parse::<f64>().expect("a number"));
                    values.extend(value);
                }
                _ => {}
            }
        }
        values
    }

    /// The `Orientation/@h` of the init teleport and of each trajectory vertex is the heading of
    /// the actor in the world frame. A pedestrian that crosses `left_to_right` has `+pi/2`, also
    /// at the time steps where it stands still (the heading does not fall to `0` there).
    #[test]
    fn test_export_to_xosc_keeps_heading_of_stopped_actor() {
        use crate::scenario::model::FrenetState;
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("pedestrian_crossing".to_string(), 0.5, 1.0, road);
        let mut ped = ActorTrajectory::new("ped".to_string(), "pedestrian".to_string());
        ped.role = ActorRole::Pedestrian;
        // The pedestrian walks at 1.5 m/s along +y, then stops.
        for (time, y, speed) in [(0.0, 0.0, 1.5), (0.5, 0.75, 1.5), (1.0, 1.5, 0.0)] {
            let mut state = State::new(
                time,
                Position::new(20.0, y),
                Velocity::new(0.0, speed),
                Acceleration::new(0.0, 0.0),
                0,
            );
            state.frenet = Some(FrenetState {
                path: "road_fwd".to_string(),
                s: 20.0,
                d: y,
                s_dot: 0.0,
                d_dot: speed,
                s_ddot: 0.0,
                d_ddot: 0.0,
                heading: std::f64::consts::FRAC_PI_2,
            });
            ped.add_state(state);
        }
        scenario.add_actor(ped);

        let xml = export_to_xosc(&scenario).expect("export should succeed");

        let headings = attribute_values(&xml, "Orientation", "h");
        // One init teleport and three trajectory vertices.
        assert_eq!(headings.len(), 4, "xosc: {xml}");
        for h in headings {
            assert!(
                (h - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
                "heading {h} must be pi/2 at every vertex"
            );
        }
    }

    /// The exported trajectory and initial teleport reference a
    /// lane id, not just a bare world position, and that id matches what
    /// `lane_index_to_xodr_id` (shared with the `.xodr` exporter) derives
    /// for the same lane index.
    #[test]
    fn test_export_to_xosc_contains_lane_position() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.5, 1.0, road.clone());

        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(0.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        ego.add_state(State::new(
            0.5,
            Position::new(7.5, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let xml = export_to_xosc(&scenario).expect("export should succeed");

        assert!(
            xml.contains("LanePosition"),
            "expected a LanePosition element in the exported .xosc"
        );

        let expected_lane_id =
            crate::scenario::lane_ids::lane_index_to_xodr_id(road.expect_straight(), 1);
        assert_eq!(
            expected_lane_id, -1,
            "lane 1 of an all-forward 2-lane road is xodr id -1"
        );
        assert!(
            xml.contains(&format!("laneId=\"{expected_lane_id}\"")),
            "expected laneId=\"{expected_lane_id}\" in:\n{xml}"
        );
        assert!(
            xml.contains(&format!("roadId=\"{XODR_ROAD_ID}\"")),
            "expected roadId=\"{XODR_ROAD_ID}\""
        );

        // No bare WorldPosition should remain now that every position is
        // lane-referenced.
        assert!(
            !xml.contains("WorldPosition"),
            "expected WorldPosition to be fully replaced by LanePosition"
        );
    }

    /// A backward-direction actor that reaches `x<0` makes
    /// `xodr_exporter::compute_road_geometry` pull the exported road's
    /// start back to cover it, so the `.xodr`'s `s=0` is
    /// no longer world `x=0`. `LanePosition`'s `s` must follow that same
    /// offset -- this is the case no example in `examples/` currently
    /// exercises (none reaches negative `x`), so it is covered here
    /// directly instead.
    #[test]
    fn test_lane_position_s_follows_road_start_for_negative_x() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 1,
            lane_width: 3.5,
            lane_directions: vec![-1],
            road_length: None,
        });
        let mut scenario = Scenario::new("backward_actor".to_string(), 0.5, 2.0, road.clone());

        // A backward-direction (direction = -1) actor driving from x=5 to
        // x=-10: reaches well past the origin.
        let mut actor = ActorTrajectory::new("back".to_string(), "npc".to_string());
        actor.add_state(State::new(
            0.0,
            Position::new(5.0, 1.75),
            Velocity::new(-15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        actor.add_state(State::new(
            1.0,
            Position::new(-10.0, 1.75),
            Velocity::new(-15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(actor);

        let (road_start_x, _) = compute_road_geometry(&scenario);
        assert!(
            road_start_x < 0.0,
            "a trajectory reaching x=-10 should pull the road start below 0, got {road_start_x}"
        );

        // `lane_position` is this file's single point of `s` computation;
        // check it directly against the offset `compute_road_geometry` just
        // reported, for both the point exactly at the pulled-back road start
        // and one 5 m past it.
        let heading = 0.0;
        let at_start = lane_position(
            road.expect_straight(),
            0,
            road_start_x,
            1.75,
            heading,
            road_start_x,
        );
        let s_at_start = at_start
            .lane_position()
            .as_ref()
            .and_then(|lp| lp.s.as_literal())
            .copied()
            .expect("s should be a literal");
        assert!(
            (s_at_start - 0.0).abs() < 1e-9,
            "world x == road_start_x must map to s=0, got {s_at_start}"
        );

        let past_start = lane_position(
            road.expect_straight(),
            0,
            road_start_x + 5.0,
            1.75,
            heading,
            road_start_x,
        );
        let s_past_start = past_start
            .lane_position()
            .as_ref()
            .and_then(|lp| lp.s.as_literal())
            .copied()
            .expect("s should be a literal");
        assert!(
            (s_past_start - 5.0).abs() < 1e-9,
            "world x == road_start_x + 5 must map to s=5, got {s_past_start}"
        );
    }

    /// The `BoundingBox` of each vehicle is the `dimensions` of its `ActorTrajectory`: the
    /// default size when the spec has no key, and the size of the key when it has one.
    #[test]
    fn test_export_to_xosc_writes_actor_dimensions() {
        use crate::dsl::types::ActorDimensions;
        let rows = [
            ("default", ActorDimensions::VEHICLE),
            (
                "custom",
                ActorDimensions {
                    length: 6.0,
                    width: 2.1,
                    height: 1.7,
                },
            ),
        ];
        for (name, size) in rows {
            let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, 1],
                road_length: None,
            });
            let mut scenario = Scenario::new("cut_in_left".to_string(), 0.5, 1.0, road);
            let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
            ego.dimensions = size;
            ego.add_state(State::new(
                0.0,
                Position::new(0.0, 5.25),
                Velocity::new(15.0, 0.0),
                Acceleration::new(0.0, 0.0),
                1,
            ));
            ego.add_state(State::new(
                0.5,
                Position::new(7.5, 5.25),
                Velocity::new(15.0, 0.0),
                Acceleration::new(0.0, 0.0),
                1,
            ));
            scenario.add_actor(ego);

            let xml = export_to_xosc(&scenario).expect("export should succeed");

            for (key, value) in [
                ("length", size.length),
                ("width", size.width),
                ("height", size.height),
            ] {
                assert!(
                    xml.contains(&format!("{key}=\"{value}\"")),
                    "row '{name}': BoundingBox must have {key}=\"{value}\""
                );
            }

            // ASAM OpenSCENARIO 1.x: `Center` is relative to the reference point of the entity.
            // The solver position is the centre of the body, so the offset is zero in `x` and
            // `y`, and half of the height in `z`.
            for (axis, expected) in [("x", 0.0), ("y", 0.0), ("z", size.height / 2.0)] {
                assert_eq!(
                    attribute_values(&xml, "Center", axis),
                    vec![expected],
                    "row '{name}': BoundingBox/Center {axis}"
                );
            }
        }
    }

    /// The declared revision is the one this file explicitly
    /// requests via `with_revision`, not an accidental dependency default.
    #[test]
    fn test_export_to_xosc_declares_explicit_revision() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.5, 1.0, road);
        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(0.0, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        ego.add_state(State::new(
            0.5,
            Position::new(7.5, 5.25),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(ego);

        let xml = export_to_xosc(&scenario).expect("export should succeed");

        assert!(xml.contains(&format!("revMajor=\"{OSC_REV_MAJOR}\"")));
        assert!(xml.contains(&format!("revMinor=\"{OSC_REV_MINOR}\"")));
    }

    #[test]
    fn test_scenario_description() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("test_scenario".to_string(), 0.5, 10.0, road);

        let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        ego.add_state(State::new(
            0.0,
            Position::new(0.0, 5.0),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        ego.add_state(State::new(
            10.0,
            Position::new(150.0, 5.0),
            Velocity::new(15.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));

        scenario.add_actor(ego);

        let desc = build_scenario_description(&scenario);

        assert!(desc.contains("test_scenario"));
        assert!(desc.contains("Duration: 10s"));
    }
}
