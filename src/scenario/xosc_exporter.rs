//! OpenSCENARIO (.xosc) export functionality
//!
//! Converts internal Scenario data structures to OpenSCENARIO XML format
//! with complete trajectory-based actions using openscenario-rs builders.

use crate::dsl::types::{ActorRole, RoadSpec, StraightRoadSpec};
use crate::error::Result;
use crate::road::{compile, LaneGraph, RoadNetwork as LaneRoadNetwork};
use crate::scenario::lane_ids::{lane_index_to_xodr_id, JunctionLayout, XODR_ROAD_ID};
use crate::scenario::model::{ActorTrajectory, Scenario, State};
use crate::scenario::visualization_common::vehicle_heading;
use crate::scenario::xodr_exporter::compute_road_geometry;
use openscenario_rs::builder::actions::trajectory::TrajectoryBuilder;
use openscenario_rs::builder::conditions::{TimeConditionBuilder, TriggerBuilder};
use openscenario_rs::builder::init::InitActionBuilder;
use openscenario_rs::builder::StoryboardBuilder;
use openscenario_rs::types::basic::{Double, OSString, Value};
use openscenario_rs::types::catalogs::locations::CatalogLocations;
use openscenario_rs::types::entities::EntityObjectChoice;
use openscenario_rs::types::enums::{ConditionEdge, ReferenceContext, Rule};
use openscenario_rs::types::geometry::Center;
use openscenario_rs::types::positions::{LanePosition, Orientation, Position};
use openscenario_rs::types::road::RoadNetwork;
use openscenario_rs::types::scenario::triggers::Trigger;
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
            .following_mode_follow()
            .with_trigger(start_at_time_zero()?);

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
    let storyboard_builder =
        storyboard_builder.with_stop_trigger(stop_at_duration(scenario.duration)?);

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
    // `with_header` writes the present time. The date comes from `file_date` instead, so that
    // `SOURCE_DATE_EPOCH` gives equal files.
    openscenario.file_header.date = OSString::literal(
        crate::scenario::model::file_date()
            .format("%Y-%m-%dT%H:%M:%S")
            .to_string(),
    );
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

/// The start trigger of each trajectory event: `SimulationTime >= 0` with the edge `none`.
///
/// The condition is true at its first check, at t = 0, thus the trajectory starts at its first
/// vertex. ASAM OpenSCENARIO 1.3, §7.6.4: a condition with an edge is false at its first check,
/// thus a `rising` condition cannot start an event at t = 0. §7.6.2.4: a condition with the edge
/// `none` is the value of its logical expression. The default trigger of the builder is `> 0`
/// with the edge `rising`. It starts the event one step late, and in that step the `SpeedAction`
/// of `Init` moves each entity along its lane (F11).
fn start_at_time_zero() -> Result<Trigger> {
    let error = |e: openscenario_rs::builder::BuilderError| {
        crate::error::ScenarioGenError::XoscExport(format!("Failed to build start trigger: {e}"))
    };
    let mut condition = TimeConditionBuilder::new()
        .time_rule(0.0, Rule::GreaterOrEqual)
        .build()
        .map_err(error)?;
    condition.condition_edge = Value::Literal(ConditionEdge::None);
    TriggerBuilder::new()
        .add_condition(condition)
        .build()
        .map_err(error)
}

/// The stop trigger of the storyboard: `SimulationTime >= duration`.
///
/// The condition is true at the step at `duration`, thus the simulator stops at the last vertex
/// of each trajectory. ASAM OpenSCENARIO 1.3, §7.6.4: a condition with an edge is true at the
/// first check after its expression becomes true. The `stop_after_time` of the builder uses
/// `> duration`. It stops one step late (F11, same pattern).
fn stop_at_duration(duration: f64) -> Result<Trigger> {
    let error = |e: openscenario_rs::builder::BuilderError| {
        crate::error::ScenarioGenError::XoscExport(format!("Failed to build stop trigger: {e}"))
    };
    let condition = TimeConditionBuilder::new()
        .time_rule(duration, Rule::GreaterOrEqual)
        .build()
        .map_err(error)?;
    TriggerBuilder::new()
        .add_condition_group()
        .add_condition(condition)
        .finish_group()
        .build()
        .map_err(error)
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
    Junction {
        layout: JunctionLayout,
        graph: LaneGraph,
    },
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
                layout: JunctionLayout::t_junction(junction).map_err(xosc_error)?,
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
            RoadFrame::Junction { layout, graph } => junction_lane_position(layout, graph, state),
        }
    }
}

/// The `LanePosition` of a state on a junction path.
///
/// The state is at `(s, d)` on its path (`State.frenet`). The lane of the path at `s` gives
/// the road and the lane id of the XODR (`JunctionLayout::lane_position`). The heading is the heading
/// of the path frame.
///
/// The offset is along `t` of the road: ASAM OpenSCENARIO 1.3 §6.3.3 puts the `t` axis of a lane
/// to the left of the `s` axis of the road, and OpenDRIVE 1.7 §6.3 puts `+t` to the left of the
/// reference line. `d` is positive to the left of the path. Lane -1 of a junction road runs along
/// the reference line and lane +1 runs against it (`JunctionRoad`). Thus the offset is `d` from
/// the centre of the lane band on lane -1, and `-d` from it on lane +1 (F16).
///
/// At the join of two lanes, the lane that ends there takes the point, except at the end of
/// the path.
fn junction_lane_position(
    layout: &JunctionLayout,
    graph: &LaneGraph,
    state: &State,
) -> Result<Position> {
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
    let at = layout
        .lane_position(&band.lane, frenet.s - band.s.lo)
        .ok_or_else(|| error(format!("the XODR has no lane `{}`", band.lane)))?;
    let centre = f64::midpoint(band.d.lo, band.d.hi);
    // `centre - d` and not `-(d - centre)`: at `d = centre` the offset is `0`, not `-0`.
    let offset = if at.lane_id < 0 {
        frenet.d - centre
    } else {
        centre - frenet.d
    };

    Ok(Position::lane(LanePosition {
        road_id: OSString::literal(at.road_id),
        lane_id: OSString::literal(at.lane_id.to_string()),
        s: Double::literal(at.s),
        offset: Some(Double::literal(offset)),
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

    /// Whether `time rule value` holds, for a `rule` of OpenSCENARIO 1.3.
    fn rule_holds(rule: &str, time: f64, value: f64) -> bool {
        match rule {
            "greaterThan" => time > value,
            "greaterOrEqual" => time >= value,
            "equalTo" => time == value,
            "lessThan" => time < value,
            "lessOrEqual" => time <= value,
            "notEqualTo" => time != value,
            other => panic!("`{other}` is not a rule of OpenSCENARIO 1.3"),
        }
    }

    /// The `(conditionEdge, delay, rule, value)` of each `SimulationTimeCondition` in each
    /// trigger element `trigger` (`StartTrigger` or `StopTrigger`) of `xml`, in document order.
    fn time_conditions(xml: &str, trigger: &str) -> Vec<(String, f64, String, f64)> {
        let mut reader = quick_xml::Reader::from_str(xml);
        let mut in_trigger = false;
        let mut edge_and_delay = None;
        let mut conditions = Vec::new();
        let attribute = |e: &quick_xml::events::BytesStart<'_>, key: &str| {
            e.attributes()
                .map(|a| a.expect("a well-formed attribute"))
                .find(|a| a.key.as_ref() == key)
                .map_or_else(|| panic!("`{key}` is missing"), |a| a.value.into_owned())
        };
        loop {
            match reader.read_event().expect("the xosc is well-formed XML") {
                quick_xml::events::Event::Eof => break,
                quick_xml::events::Event::Start(e) if e.name().as_ref() == trigger => {
                    in_trigger = true;
                }
                quick_xml::events::Event::End(e) if e.name().as_ref() == trigger => {
                    in_trigger = false;
                }
                quick_xml::events::Event::Start(e)
                    if in_trigger && e.name().as_ref() == "Condition" =>
                {
                    let delay = attribute(&e, "delay").parse().expect("a number");
                    edge_and_delay = Some((attribute(&e, "conditionEdge"), delay));
                }
                quick_xml::events::Event::Empty(e)
                    if in_trigger && e.name().as_ref() == "SimulationTimeCondition" =>
                {
                    let (edge, delay) = edge_and_delay.take().expect("a Condition around it");
                    let value = attribute(&e, "value").parse().expect("a number");
                    conditions.push((edge, delay, attribute(&e, "rule"), value));
                }
                _ => {}
            }
        }
        conditions
    }

    /// Each trajectory event starts at the first check of its trigger, at simulation time 0.
    /// The rules are from ASAM OpenSCENARIO 1.3:
    /// - §7.6.4: a condition with an edge is `false` at its first check. Thus a `rising`
    ///   condition cannot start an event at t = 0, and it never starts an event on an
    ///   expression that is `true` from the start.
    /// - §7.6.2.4: a condition with the edge `none` is the value of its logical expression.
    /// - A `delay` above 0 moves the start by that time.
    ///
    /// Thus each condition has the edge `none` and the delay 0, and its
    /// `SimulationTimeCondition` holds at t = 0. The default trigger of the builder
    /// (`> 0`, `rising`) starts the event one step late (F11).
    #[test]
    fn test_export_to_xosc_starts_each_trajectory_at_time_zero() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let mut scenario = Scenario::new("cut_in_left".to_string(), 0.5, 0.5, road);
        for (id, y) in [("ego", 1.75), ("npc", 5.25)] {
            let mut actor = ActorTrajectory::new(id.to_string(), id.to_string());
            for (time, x) in [(0.0, 0.0), (0.5, 7.5)] {
                actor.add_state(State::new(
                    time,
                    Position::new(x, y),
                    Velocity::new(15.0, 0.0),
                    Acceleration::new(0.0, 0.0),
                    usize::from(y > 3.5),
                ));
            }
            scenario.add_actor(actor);
        }

        let xml = export_to_xosc(&scenario).expect("export should succeed");

        let conditions = time_conditions(&xml, "StartTrigger");
        // One event for each actor.
        assert_eq!(conditions.len(), 2, "xosc: {xml}");
        for (edge, delay, rule, value) in conditions {
            let holds_at_zero = rule_holds(&rule, 0.0, value);
            assert!(
                edge == "none" && delay == 0.0 && holds_at_zero,
                "the condition (edge {edge}, delay {delay}, time {rule} {value}) is false at t = 0"
            );
        }
    }

    /// The storyboard stops at the last vertex of each trajectory, at `duration`, and not one
    /// step later. The rules are from ASAM OpenSCENARIO 1.3:
    /// - §7.6.4: a condition with an edge is `false` at its first check, and it is `true` at
    ///   the first check after its expression becomes `true`.
    /// - §7.6.2.4: a condition with the edge `none` is the value of its logical expression.
    ///
    /// Thus the `SimulationTimeCondition` of the stop trigger is `false` at the step before
    /// `duration` and `true` at `duration`. The default trigger of the builder (`> duration`)
    /// is `true` only at the step after `duration` (F11, same pattern).
    #[test]
    fn test_export_to_xosc_stops_at_the_duration() {
        let road = crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
            num_lanes: 1,
            lane_width: 3.5,
            lane_directions: vec![1],
            road_length: None,
        });
        let (duration, time_step) = (2.0, 0.5);
        let mut scenario = Scenario::new("stop".to_string(), time_step, duration, road);
        let mut actor = ActorTrajectory::new("ego".to_string(), "ego".to_string());
        for time in [0.0, 0.5, 1.0, 1.5, 2.0] {
            actor.add_state(State::new(
                time,
                Position::new(15.0 * time, 1.75),
                Velocity::new(15.0, 0.0),
                Acceleration::new(0.0, 0.0),
                0,
            ));
        }
        scenario.add_actor(actor);

        let xml = export_to_xosc(&scenario).expect("export should succeed");

        let conditions = time_conditions(&xml, "StopTrigger");
        // The storyboard has one stop trigger, with one condition.
        assert_eq!(conditions.len(), 1, "xosc: {xml}");
        let (edge, delay, rule, value) = &conditions[0];
        // §7.6.4: a `falling` edge is true only when the expression changes to false, which
        // a time that only grows never does. `rising` and `none` fire at `duration`.
        assert!(
            (edge == "rising" || edge == "none")
                && *delay == 0.0
                && rule_holds(rule, duration, *value)
                && !rule_holds(rule, duration - time_step, *value),
            "the stop condition (edge {edge}, delay {delay}, time {rule} {value}) must be false \
             at t = {} and true at t = {duration}",
            duration - time_step
        );
    }

    /// ASAM OpenSCENARIO 1.3 §6.3.3: the `offset` of a `LanePosition` is along the `t` axis of
    /// the lane, which points to the left of the `s` axis of the road. OpenDRIVE 1.7 §6.3: `t`
    /// is positive to the left of the reference line. §9: lane ids ascend in `+t`, thus lane
    /// +1 is to the left of the reference line and lane -1 to the right.
    ///
    /// The T-junction (`RoadNetwork::t_junction`) has `w = 3.5`, `c = 2`, `L = 50`, thus the
    /// arm lanes end at `e = w + c = 5.5` from the centre. In the XODR, lane -1 of each arm
    /// runs along the reference line and lane +1 runs against it; the reference line is the
    /// line between the two lanes (`JunctionRoad`). Each actor is `d = 0.5` to the left of
    /// its path, at `s = 10` on the first lane of the path.
    ///
    /// - `straight_nb` starts on `south_in`: `x = w/2`, to the north. The south arm (road 2)
    ///   has its reference line on `x = 0`, to the north, thus `t = -x`, and its lane -1 has
    ///   its centre at `t = -w/2`. To the left of a north-bound actor is `-x`: the actor is at
    ///   `x = w/2 - 0.5`, thus `t = -w/2 + 0.5` and the offset is `+0.5`.
    /// - `straight_sb` starts on `north_in`: `x = -w/2`, to the south. The north arm (road 3)
    ///   has its reference line on `x = 0`, to the north (along `north_out`), thus `t = -x`,
    ///   and its lane +1 has its centre at `t = +w/2`. To the left of a south-bound actor is
    ///   `+x`: the actor is at `x = -w/2 + 0.5`, thus `t = w/2 - 0.5` and the offset is `-0.5`.
    #[test]
    fn test_junction_lane_position_offset_is_along_the_t_axis_of_the_road() {
        use crate::dsl::types::TJunctionSpec;
        use crate::scenario::model::FrenetState;
        use std::f64::consts::FRAC_PI_2;
        let (w, edge, arm) = (3.5, 5.5, 50.0);
        let (s, d) = (10.0, 0.5);
        // (path, world (x, y) at `s`, heading, (road id, lane id, offset))
        let rows = [
            (
                "straight_nb",
                (w / 2.0 - d, -edge - arm + s),
                FRAC_PI_2,
                (2.0, -1.0, 0.5),
            ),
            (
                "straight_sb",
                (-w / 2.0 + d, edge + arm - s),
                -FRAC_PI_2,
                (3.0, 1.0, -0.5),
            ),
        ];
        for (path, (x, y), heading, (road_id, lane_id, offset)) in rows {
            let road = crate::dsl::types::RoadSpec::TJunction(TJunctionSpec {
                lane_width: w,
                corner: 2.0,
                arm_length: arm,
            });
            let mut scenario = Scenario::new("crossing_conflict".to_string(), 0.1, 0.1, road);
            let mut actor = ActorTrajectory::new("ego".to_string(), "ego".to_string());
            let along = (heading.cos(), heading.sin());
            for (time, ds) in [(0.0, 0.0), (0.1, 1.0)] {
                let mut state = State::new(
                    time,
                    Position::new(x + ds * along.0, y + ds * along.1),
                    Velocity::new(10.0 * along.0, 10.0 * along.1),
                    Acceleration::new(0.0, 0.0),
                    0,
                );
                state.frenet = Some(FrenetState {
                    path: path.to_string(),
                    s: s + ds,
                    d,
                    s_dot: 10.0,
                    d_dot: 0.0,
                    s_ddot: 0.0,
                    d_ddot: 0.0,
                    heading,
                });
                actor.add_state(state);
            }
            scenario.add_actor(actor);

            let xml = export_to_xosc(&scenario).expect("export should succeed");

            // The init teleport and two trajectory vertices.
            for (attr, expected) in [("roadId", road_id), ("laneId", lane_id), ("offset", offset)] {
                let values = attribute_values(&xml, "LanePosition", attr);
                assert_eq!(values.len(), 3, "path `{path}`: xosc: {xml}");
                for value in values {
                    assert!(
                        (value - expected).abs() < 1e-9,
                        "path `{path}`: LanePosition/@{attr} is {value}, must be {expected}"
                    );
                }
            }
        }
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
