//! Validate the artifacts we actually ship (SW-05).
//!
//! Before this file, `.xosc` and `.xodr` output was never parsed, let alone
//! schema-validated — `tests/export_coverage_test.rs` only ran substring
//! checks like `xosc.contains("OpenSCENARIO") || xosc.contains("<?xml")`,
//! which is true of nearly any XML document. This file:
//!
//! 1. XSD-validates every generated `.xosc` against the real OpenSCENARIO
//!    schema. The `.xosc` is the file that the CLI writes:
//!    `export_scenario_to_xosc_with_road_file`, with a `<LogicFile>` that
//!    points to the `.xodr`.
//! 2. Round-trips every `.xosc` through `openscenario_rs::parse_from_str`
//!    and checks entity count, actor names and trajectory vertex count
//!    survive, and each actor has the right entity type (`Pedestrian` or
//!    `Vehicle`).
//! 3. Structurally walks every `.xodr`: geometry continuity, road length
//!    vs. the sum of its geometries, lane-section `s` monotonicity, and
//!    that every lane section has a `<center>`.
//! 4. Parses every `.svg` as XML and checks its `viewBox` contains every
//!    actor marker drawn onto it.
//!
//! Driven by the solvable examples from `tests/common/mod.rs` (derived from
//! the example corpus on disk, never a hand-written list), so a new example is
//! swept in automatically. Each example is generated once and all checks run
//! on that one scenario. Artifacts are generated fresh into memory (nothing is
//! read from or written to `output/`, which is stale and gitignored).
//!
//! ## Locating the XSD
//!
//! `openscenario-rs` 0.6.0 comes from crates.io. The crate bundles its own
//! `Schema/OpenSCENARIO.xsd`, but this test cannot name a path inside the
//! cargo registry. `OpenSCENARIO.xsd` is a single self-contained file (no
//! `xsd:include`s), so a copy sits byte for byte in
//! `tests/schemas/OpenSCENARIO.xsd`, next to the ASAM `NOTICE` file that goes
//! with it. A manual re-copy is needed if the schema is ever upgraded: no
//! automated sync exists, so the two copies can drift without notice.
//!
//! `XSD_LOCK`, `xsd_path` and `validate_against_xsd` live in
//! `tests/common/artifacts.rs`.

mod common;

use std::collections::HashMap;

use uom::si::length::meter;

use common::artifacts::validate_against_xsd;
use openscenario_rs::types::actions::movement::{RoutingActionChoice, TrajectoryRefChoice};
use openscenario_rs::types::entities::EntityObjectChoice;
use openscenario_rs::types::geometry::shapes::ShapeChoice;
use openscenario_rs::types::scenario::story::{StoryActionChoice, StoryPrivateActionChoice};
use scenario_weaver::dsl::types::ActorRole;
use scenario_weaver::dsl::types::{RoadSpec, ScenarioSpec, StraightRoadSpec};
use scenario_weaver::scenario::model::{
    Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
};
use scenario_weaver::{
    export_scenario_to_svg, export_scenario_to_xodr, export_scenario_to_xosc_with_road_file,
};

/// Numeric tolerance for geometry-continuity comparisons.
///
/// Not `tests/common/invariants.rs::TOL` (1e-6, calibrated to Z3's exact
/// rationals): the xodr/xosc exporters do their own f64 arithmetic
/// (`road_length = max_x * 1.2`, trigonometric lane offsets) on top of the
/// solver's output, so a slightly looser but still tight bound is used here.
const EPS: f64 = 1e-6;

/// The name that the CLI gives the `.xodr` of a single scenario (`src/main.rs`). The `.xosc`
/// points to it with `<LogicFile filepath="...">`.
const XODR_FILE: &str = "scenario.xodr";

// ---------------------------------------------------------------------------
// .xosc: round-trip through openscenario_rs::parse_from_str
// ---------------------------------------------------------------------------

/// One trajectory vertex as the `.xosc` stores it: the `LanePosition`
/// `roadId`, `laneId`, `s` and `offset`, and the vertex `time`.
struct XoscVertex {
    road_id: String,
    lane_id: i64,
    s: f64,
    offset: f64,
    time: f64,
}

/// Every vertex of every actor's trajectory in a parsed `.xosc`, in file
/// order, keyed by actor id.
///
/// Walks `Storyboard -> Story -> Act -> ManeuverGroup -> Maneuver -> Event ->
/// Action -> PrivateAction -> RoutingAction -> FollowTrajectoryAction`. The
/// exporter (`src/scenario/xosc_exporter.rs`) gives every actor its own Act
/// with a single-entity ManeuverGroup (`actors.entity_refs[0]`), so the
/// first (and only) entity ref on a maneuver group identifies which actor
/// that act's trajectory belongs to.
///
/// The trajectory itself is read from wherever this `openscenario-rs`
/// version serializes it: `TrajectoryRef` (the XSD-required spot, which
/// 0.6.0's builder emits — `<TrajectoryRef><Trajectory>...`) with the
/// deprecated direct `<Trajectory>` child (0.5.x's spot) kept as a
/// fallback, so the walk does not silently count 0 again on the next
/// relocation.
fn xosc_trajectory_vertices(
    doc: &openscenario_rs::types::scenario::storyboard::OpenScenario,
    label: &str,
) -> HashMap<String, Vec<XoscVertex>> {
    let mut out = HashMap::new();
    let Some(storyboard) = &doc.storyboard else {
        return out;
    };

    for story in &storyboard.stories {
        for act in &story.acts {
            for group in &act.maneuver_groups {
                let Some(actor_id) = group
                    .actors
                    .entity_refs
                    .first()
                    .and_then(|e| e.entity_ref.as_literal())
                else {
                    continue;
                };

                let mut vertices_out = Vec::new();
                for maneuver in &group.maneuvers {
                    for event in &maneuver.events {
                        for action in &event.actions {
                            if let StoryActionChoice::PrivateAction(pa) = &action.action {
                                if let StoryPrivateActionChoice::RoutingAction(ra) = &pa.action {
                                    if let RoutingActionChoice::FollowTrajectoryAction(fta) =
                                        &ra.routing_choice
                                    {
                                        let traj = fta.trajectory.as_ref().or_else(|| {
                                            fta.trajectory_ref.as_ref().and_then(|tr| {
                                                match &tr.trajectory_ref {
                                                    TrajectoryRefChoice::Trajectory(t) => {
                                                        Some(t.as_ref())
                                                    }
                                                    TrajectoryRefChoice::CatalogReference(_) => {
                                                        None
                                                    }
                                                }
                                            })
                                        });
                                        if let Some(traj) = traj {
                                            if let ShapeChoice::Polyline(vertices) =
                                                &traj.shape.choice
                                            {
                                                for v in vertices.vertices.iter() {
                                                    let lane = v
                                                        .position
                                                        .lane_position()
                                                        .unwrap_or_else(|| {
                                                            panic!(
                                                                "{label}: actor '{actor_id}' vertex is not a LanePosition"
                                                            )
                                                        });
                                                    let literal = |d: &openscenario_rs::types::basic::Double, what: &str| {
                                                        *d.as_literal().unwrap_or_else(|| {
                                                            panic!(
                                                                "{label}: actor '{actor_id}' vertex {what} is not a literal"
                                                            )
                                                        })
                                                    };
                                                    let text = |v: &openscenario_rs::types::basic::OSString, what: &str| {
                                                        v.as_literal().cloned().unwrap_or_else(|| {
                                                            panic!(
                                                                "{label}: actor '{actor_id}' vertex {what} is not a literal"
                                                            )
                                                        })
                                                    };
                                                    vertices_out.push(XoscVertex {
                                                        road_id: text(&lane.road_id, "roadId"),
                                                        lane_id: text(&lane.lane_id, "laneId")
                                                            .parse()
                                                            .unwrap_or_else(|e| {
                                                                panic!(
                                                                    "{label}: actor '{actor_id}' vertex laneId is not an integer: {e}"
                                                                )
                                                            }),
                                                        s: literal(&lane.s, "s"),
                                                        offset: lane
                                                            .offset
                                                            .as_ref()
                                                            .map_or(0.0, |o| literal(o, "offset")),
                                                        time: v
                                                            .time
                                                            .as_ref()
                                                            .map(|t| literal(t, "time"))
                                                            .unwrap_or_else(|| {
                                                                panic!(
                                                                    "{label}: actor '{actor_id}' vertex has no time"
                                                                )
                                                            }),
                                                    });
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                out.insert(actor_id.clone(), vertices_out);
            }
        }
    }

    out
}

/// The `.xosc` round-trips through `openscenario_rs::parse_from_str` with
/// entity count, actor names, and every trajectory vertex preserved.
///
/// This catches errors that XSD validation alone misses: XSD checks "is this
/// a legal document", not "does it say the same thing the `Scenario` we
/// started from said".
///
/// A vertex is a `LanePosition`. The exporter
/// (`xosc_exporter::lane_position`) writes `s = x - road_start_x` and
/// `offset = y - lane_center`, where `road_start_x` is the start of the
/// `.xodr` reference line and `lane_center = lane * lane_width + lane_width / 2`.
/// This check reads `road_start_x` from the exported `.xodr` and compares
/// `x`, `y` and `time` of each vertex with the state at the same index.
///
/// On a `t_junction` road a vertex names one road of the junction `.xodr`. The
/// check computes the world point of the vertex from the `<geometry>` of that
/// road ([`xodr_vertex_world`]), not from the map of the crate.
fn check_xosc_round_trip(
    name: &str,
    scenario: &Scenario,
    xosc: &str,
    xodr: &opendrive::core::OpenDrive,
) {
    let doc = openscenario_rs::parse_from_str(xosc)
        .unwrap_or_else(|e| panic!("{name}: xosc did not round-trip through parse_from_str: {e}"));

    let entities = doc
        .entities
        .as_ref()
        .unwrap_or_else(|| panic!("{name}: round-tripped document has no <Entities>"));
    assert_eq!(
        entities.scenario_objects.len(),
        scenario.actors.len(),
        "{name}: entity count not preserved"
    );

    let mut parsed_names: Vec<&str> = entities
        .scenario_objects
        .iter()
        .map(|so| so.name.as_literal().map_or("", String::as_str))
        .collect();
    parsed_names.sort_unstable();
    let mut actor_ids: Vec<&str> = scenario.actors.iter().map(|a| a.id.as_str()).collect();
    actor_ids.sort_unstable();
    assert_eq!(parsed_names, actor_ids, "{name}: actor names not preserved");

    // The XSD accepts a pedestrian exported as a `Vehicle`, so check the
    // entity type of each `ScenarioObject` against the actor's role.
    for actor in &scenario.actors {
        let object = entities
            .scenario_objects
            .iter()
            .find(|so| so.name.as_literal().map(String::as_str) == Some(actor.id.as_str()))
            .unwrap_or_else(|| panic!("{name}: no ScenarioObject for actor '{}'", actor.id));
        let is_pedestrian = matches!(object.entity, EntityObjectChoice::Pedestrian(_));
        let is_vehicle = matches!(object.entity, EntityObjectChoice::Vehicle(_));
        if actor.role == ActorRole::Pedestrian {
            assert!(
                is_pedestrian,
                "{name}: pedestrian actor '{}' is not exported as a Pedestrian entity",
                actor.id
            );
        } else {
            assert!(
                is_vehicle,
                "{name}: {:?} actor '{}' is not exported as a Vehicle entity",
                actor.role, actor.id
            );
        }
    }

    let road_start_x = xodr.road[0].plan_view.geometry[0].x.get::<meter>();
    let lane_width = scenario.road.lane_width();
    let vertices = xosc_trajectory_vertices(&doc, name);
    for actor in &scenario.actors {
        let got = vertices.get(actor.id.as_str()).unwrap_or_else(|| {
            panic!(
                "{name}: no FollowTrajectoryAction found for actor '{}'",
                actor.id
            )
        });
        assert_eq!(
            got.len(),
            actor.states.len(),
            "{name}: actor '{}' trajectory vertex count not preserved ({} states in, {} vertices out)",
            actor.id,
            actor.states.len(),
            got.len()
        );
        for (i, (vertex, state)) in got.iter().zip(&actor.states).enumerate() {
            let (x, y) = if scenario.road.as_straight().is_some() {
                let lane_center = state.lane() as f64 * lane_width + lane_width / 2.0;
                (vertex.s + road_start_x, vertex.offset + lane_center)
            } else {
                xodr_vertex_world(xodr, vertex, name)
            };
            assert!(
                (x - state.position().x).abs() < EPS
                    && (y - state.position().y).abs() < EPS
                    && (vertex.time - state.time).abs() < EPS,
                "{name}: actor '{}' vertex {i} is (x={x}, y={y}, t={}) but the state is (x={}, y={}, t={})",
                actor.id,
                vertex.time,
                state.position().x,
                state.position().y,
                state.time
            );
        }
    }
}

/// The road of `doc` with the id `id`.
fn xodr_road<'a>(
    doc: &'a opendrive::core::OpenDrive,
    id: &str,
) -> Option<&'a opendrive::road::Road> {
    doc.road.iter().find(|r| r.id == id)
}

/// The width (`<width a=…>`) of each lane of one side of the first lane section of `road`,
/// keyed by lane id.
fn xodr_lane_widths(road: &opendrive::road::Road) -> HashMap<i64, f64> {
    let section = road.lanes.lane_section.first();
    let right = section
        .right
        .iter()
        .flat_map(|r| r.lane.iter().map(|l| (l.id, &l.base)));
    let left = section
        .left
        .iter()
        .flat_map(|l| l.lane.iter().map(|l| (l.id, &l.base)));
    right
        .chain(left)
        .filter_map(|(id, base)| {
            base.choice.iter().find_map(|c| match c {
                opendrive::lane::lane_choice::LaneChoice::Width(w) => Some((id, w.a)),
                opendrive::lane::lane_choice::LaneChoice::Border(_) => None,
            })
        })
        .collect()
}

/// The lateral position `t` of the centre of lane `lane_id` of `road`: the sum of the
/// widths of the lanes between it and the reference line, plus half its own width. The
/// sign is the sign of the lane id: in ASAM OpenDRIVE, positive ids are on the left.
fn xodr_lane_centre_t(road: &opendrive::road::Road, lane_id: i64) -> Option<f64> {
    let widths = xodr_lane_widths(road);
    let own = *widths.get(&lane_id)?;
    let inner: f64 = (1..lane_id.abs())
        .map(|k| widths.get(&(k * lane_id.signum())).copied())
        .sum::<Option<f64>>()?;
    Some(lane_id.signum() as f64 * (inner + own / 2.0))
}

/// The world point of a `LanePosition`: the centre of lane `laneId` of road `roadId` of
/// the `.xodr` at `s`, moved by `offset` to the left.
fn xodr_vertex_world(
    doc: &opendrive::core::OpenDrive,
    vertex: &XoscVertex,
    name: &str,
) -> (f64, f64) {
    let road = xodr_road(doc, &vertex.road_id)
        .unwrap_or_else(|| panic!("{name}: the .xodr has no road '{}'", vertex.road_id));
    let t = xodr_lane_centre_t(road, vertex.lane_id).unwrap_or_else(|| {
        panic!(
            "{name}: road '{}' has no lane {}",
            vertex.road_id, vertex.lane_id
        )
    });
    let (x, y, _) = common::artifacts::xodr_world(road, vertex.s, t + vertex.offset);
    (x, y)
}

/// [`check_xodr_road_length_covers_trajectories`] and
/// [`check_actors_stay_within_road_surface`] on a `t_junction` road, where each actor
/// drives on a sequence of roads. Each `LanePosition` of the `.xosc` must name a road of
/// the `.xodr` and an `s` inside `[0, length]` of that road, and its `t` (lane centre
/// plus `offset`) must be inside the lanes of that road.
fn check_junction_positions_on_xodr_roads(
    name: &str,
    xosc: &str,
    doc: &opendrive::core::OpenDrive,
    failures: &mut Vec<String>,
) {
    let parsed = openscenario_rs::parse_from_str(xosc)
        .unwrap_or_else(|e| panic!("{name}: xosc did not parse: {e}"));
    let mut vertices: Vec<_> = xosc_trajectory_vertices(&parsed, name)
        .into_iter()
        .collect();
    vertices.sort_by(|a, b| a.0.cmp(&b.0));
    for (actor, path) in &vertices {
        for vertex in path {
            let at = format!("{name}: actor '{actor}' at t={}", vertex.time);
            let Some(road) = xodr_road(doc, &vertex.road_id) else {
                failures.push(format!("{at}: the .xodr has no road '{}'", vertex.road_id));
                continue;
            };
            let length = road.length.get::<meter>();
            if vertex.s < -EPS || vertex.s > length + EPS {
                failures.push(format!(
                    "{at}: s={:.2} outside road '{}' [0, {length:.2}]",
                    vertex.s, road.id
                ));
            }
            let widths = xodr_lane_widths(road);
            let left: f64 = widths
                .iter()
                .filter(|(id, _)| **id > 0)
                .map(|(_, w)| w)
                .sum();
            let right: f64 = widths
                .iter()
                .filter(|(id, _)| **id < 0)
                .map(|(_, w)| w)
                .sum();
            match xodr_lane_centre_t(road, vertex.lane_id) {
                Some(centre) => {
                    let t = centre + vertex.offset;
                    if t < -right - EPS || t > left + EPS {
                        failures.push(format!(
                            "{at}: t={t:.2} outside road '{}' surface [{:.2}, {left:.2}]",
                            road.id, -right
                        ));
                    }
                }
                None => failures.push(format!(
                    "{at}: road '{}' has no lane {}",
                    road.id, vertex.lane_id
                )),
            }
        }
    }
}

// ---------------------------------------------------------------------------
// .xodr: structural walk
// ---------------------------------------------------------------------------

fn xodr_for(scenario: &Scenario, spec: &ScenarioSpec, label: &str) -> opendrive::core::OpenDrive {
    let xodr = export_scenario_to_xodr(scenario, spec)
        .unwrap_or_else(|e| panic!("{label}: xodr export failed: {e}"));
    opendrive::core::OpenDrive::from_xml_str(&xodr)
        .unwrap_or_else(|e| panic!("{label}: xodr did not parse: {e}"))
}

/// The `.xodr`: geometry continuity (`s + length` of
/// one `<geometry>` equals the next `s`), road `length` equal to the sum of
/// its geometries' lengths, lane-section `s` values monotonic, and every
/// `<laneSection>` has a `<center>`.
///
/// The last point is enforced by the `opendrive` crate's own type
/// (`LaneSection::center: Center`, not `Option<Center>`) rather than
/// asserted here: a `<laneSection>` missing `<center>` would fail to parse
/// at all, so parsing the `.xodr` already proves it for every example that
/// reaches this point.
fn check_xodr_structure(name: &str, doc: &opendrive::core::OpenDrive) {
    for road in &doc.road {
        let geometries: Vec<_> = road.plan_view.geometry.iter().collect();
        for pair in geometries.windows(2) {
            let end = pair[0].s.get::<meter>() + pair[0].length.get::<meter>();
            let next_s = pair[1].s.get::<meter>();
            assert!(
                    (end - next_s).abs() < EPS,
                    "{name}: road '{}' geometry discontinuity: segment ends at s={end}, next starts at s={next_s}",
                    road.id
                );
        }

        let sum_of_lengths: f64 = geometries.iter().map(|g| g.length.get::<meter>()).sum();
        let road_length = road.length.get::<meter>();
        assert!(
            (sum_of_lengths - road_length).abs() < EPS,
            "{name}: road '{}' length {road_length} != sum of geometry lengths {sum_of_lengths}",
            road.id
        );

        let mut prev_s: Option<f64> = None;
        for section in &road.lanes.lane_section {
            if let Some(prev) = prev_s {
                assert!(
                    section.s + EPS >= prev,
                    "{name}: road '{}' lane-section s not monotonic: {prev} then {}",
                    road.id,
                    section.s
                );
            }
            prev_s = Some(section.s);
            // `center` is present by construction — see doc comment above.
            let _ = &section.center;
        }
    }
}

/// A side of the reference line of a road.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Side {
    Right,
    Left,
}

/// A straight road with `lane_directions` and one actor in each lane, for 0.2 s. The actor of
/// lane `i` is `lane<i>`. It drives at 10 m/s in the direction of its lane, 0.4 m to the left
/// (`+y`) of the lane centre `y = (i + 0.5)·w`.
fn one_actor_in_each_lane(lane_directions: &[i32]) -> Scenario {
    const LANE_WIDTH: f64 = 3.5;
    const LEFT_OF_CENTRE: f64 = 0.4;
    let mut scenario = Scenario::new(
        "lane_ids".to_string(),
        0.1,
        0.2,
        RoadSpec::Straight(StraightRoadSpec {
            num_lanes: lane_directions.len(),
            lane_width: LANE_WIDTH,
            lane_directions: lane_directions.to_vec(),
            road_length: Some(100.0),
        }),
    );
    for (lane, &direction) in lane_directions.iter().enumerate() {
        let mut actor = ActorTrajectory::new(format!("lane{lane}"), "npc".to_string());
        let vx = 10.0 * f64::from(direction);
        let y = (lane as f64 + 0.5) * LANE_WIDTH + LEFT_OF_CENTRE;
        for step in 0..3 {
            let time = 0.1 * f64::from(step);
            actor.add_state(State::new(
                time,
                Position::new(50.0 + vx * time, y),
                Velocity::new(vx, 0.0),
                Acceleration::new(0.0, 0.0),
                lane,
            ));
        }
        scenario.add_actor(actor);
    }
    scenario
}

/// The OpenDRIVE lane ids of a straight road agree with a fixed table.
///
/// The table comes from ASAM OpenDRIVE 1.7.0 and from the layout of the `.xodr`, not from the
/// crate:
/// - §6.3: `t` is positive to the left of the reference line. The reference line of the
///   `.xodr` runs in `+x`, thus `+t` is `+y`.
/// - §9 and §9.1: the centre lane has the id 0. The lanes on its left have positive ids, the
///   lanes on its right have negative ids. The ids start at 1 next to the centre lane and
///   count outward. The `.xodr` has no `<laneOffset>`, thus the centre lane is the reference
///   line (§9.3).
/// - §8: a road with no `rule` attribute has right-hand traffic. Thus a forward lane
///   (direction 1, `+x`, the direction of the reference line) is on the right, and a backward
///   lane is on the left.
/// - Lane `i` of the scenario covers `y` from `i·w` to `(i + 1)·w`. Lane 0 has the lowest `y`.
///
/// For each road of the table, the test checks:
/// 1. The driving lanes of the `.xodr` have the ids of the table, on the sides of the table.
/// 2. The `.xodr` puts the centre of the lane of each row at `y = (i + 0.5)·w`. The reference
///    line and the lane widths of the `.xodr` give the `t` of that centre.
/// 3. Each vertex of actor `lane<i>` in the `.xosc` that the CLI writes names the road of the
///    `.xodr` and the lane id of the row, and the `.xodr` puts the vertex at the position of
///    the actor.
#[test]
fn straight_road_lane_ids_follow_opendrive() {
    use Side::{Left, Right};
    // (lane index of the scenario, OpenDRIVE lane id, side of the reference line)
    type Row = (usize, i64, Side);
    // (lane_directions, rows)
    let table: [(&[i32], &[Row]); 3] = [
        (&[1, 1], &[(0, -2, Right), (1, -1, Right)]),
        (&[1, 1, -1], &[(0, -2, Right), (1, -1, Right), (2, 1, Left)]),
        (
            &[1, 1, 1],
            &[(0, -3, Right), (1, -2, Right), (2, -1, Right)],
        ),
    ];
    // The exporter reads `rules:` and `max_velocity` of the spec. The road comes from the
    // scenario.
    let spec = common::parse_example("cut_in_left.yaml");
    let mut failures = Vec::new();
    for (directions, rows) in table {
        let label = format!("lane_directions {directions:?}");
        let scenario = one_actor_in_each_lane(directions);
        let lane_width = scenario.road.lane_width();
        let doc = xodr_for(&scenario, &spec, &label);
        let road = &doc.road[0];

        // 1. The driving lanes of each side of the reference line.
        let section = road.lanes.lane_section.first();
        let driving = |t: &opendrive::lane::lane_type::LaneType| {
            *t == opendrive::lane::lane_type::LaneType::Driving
        };
        let mut right: Vec<i64> = section
            .right
            .iter()
            .flat_map(|r| r.lane.iter())
            .filter(|l| driving(&l.base.r#type))
            .map(|l| l.id)
            .collect();
        let mut left: Vec<i64> = section
            .left
            .iter()
            .flat_map(|l| l.lane.iter())
            .filter(|l| driving(&l.base.r#type))
            .map(|l| l.id)
            .collect();
        right.sort_unstable();
        left.sort_unstable();
        let expected = |side: Side| {
            let mut ids: Vec<i64> = rows
                .iter()
                .filter(|row| row.2 == side)
                .map(|row| row.1)
                .collect();
            ids.sort_unstable();
            ids
        };
        if right != expected(Right) || left != expected(Left) {
            failures.push(format!(
                "{label}: the .xodr has the driving lanes {right:?} on the right and {left:?} on \
                 the left, expected {:?} and {:?}",
                expected(Right),
                expected(Left)
            ));
        }

        // 2. The centre of the lane of each row.
        for &(lane, id, _) in rows {
            let want = (lane as f64 + 0.5) * lane_width;
            match xodr_lane_centre_t(road, id) {
                Some(t) => {
                    let (_, y, _) = common::artifacts::xodr_world(road, 0.0, t);
                    if (y - want).abs() > EPS {
                        failures.push(format!(
                            "{label}: the .xodr puts the centre of lane {id} at y = {y}, but \
                             lane {lane} of the scenario has its centre at y = {want}"
                        ));
                    }
                }
                None => failures.push(format!("{label}: the .xodr has no lane {id}")),
            }
        }

        // 3. The `.xosc` that the CLI writes.
        let xosc = export_scenario_to_xosc_with_road_file(&scenario, XODR_FILE)
            .unwrap_or_else(|e| panic!("{label}: xosc export failed: {e}"));
        let parsed = openscenario_rs::parse_from_str(&xosc)
            .unwrap_or_else(|e| panic!("{label}: xosc did not parse: {e}"));
        let vertices = xosc_trajectory_vertices(&parsed, &label);
        for &(lane, id, _) in rows {
            let actor_id = format!("lane{lane}");
            let actor = scenario
                .get_actor(&actor_id)
                .unwrap_or_else(|| panic!("{label}: no actor {actor_id}"));
            let Some(got) = vertices.get(&actor_id) else {
                failures.push(format!(
                    "{label}: the .xosc has no trajectory of {actor_id}"
                ));
                continue;
            };
            if got.len() != actor.states.len() {
                failures.push(format!(
                    "{label}: {actor_id} has {} vertices and {} states",
                    got.len(),
                    actor.states.len()
                ));
            }
            for (vertex, state) in got.iter().zip(&actor.states) {
                if vertex.road_id != road.id || vertex.lane_id != id {
                    failures.push(format!(
                        "{label}: {actor_id} at t = {} is on road '{}' lane {}, expected road \
                         '{}' lane {id}",
                        vertex.time, vertex.road_id, vertex.lane_id, road.id
                    ));
                    continue;
                }
                let (x, y) = xodr_vertex_world(&doc, vertex, &label);
                let at = state.position();
                if (x - at.x).abs() > EPS || (y - at.y).abs() > EPS {
                    failures.push(format!(
                        "{label}: the .xodr puts {actor_id} at t = {} at ({x}, {y}), but the \
                         actor is at ({}, {})",
                        vertex.time, at.x, at.y
                    ));
                }
            }
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// Road `length` must be at least as large as the furthest longitudinal
/// position (`x`) any actor reaches — otherwise a trajectory runs off the
/// end of the road a downstream simulator loaded it onto. The road's `s`
/// range (`geometry.x` .. `geometry.x + length`) must also cover the
/// *nearest* `x` any actor reaches, so a backward-direction actor with
/// `x < 0` does not land at a negative, out-of-range `s` (M12).
///
/// Fixed by SW-16: `compute_road_geometry` now takes
/// `max(spec_length, trajectory_extent * margin)` for the length, and pulls
/// the geometry's start `x` back to cover the most negative observed `x`.
fn check_xodr_road_length_covers_trajectories(
    name: &str,
    scenario: &Scenario,
    doc: &opendrive::core::OpenDrive,
    failures: &mut Vec<String>,
) {
    let road = &doc.road[0];
    let road_length = road.length.get::<meter>();
    let start_x = road.plan_view.geometry[0].x.get::<meter>();
    let end_x = start_x + road_length;

    let xs: Vec<f64> = scenario
        .actors
        .iter()
        .flat_map(|a| a.states.iter())
        .map(|s| s.position().x)
        .collect();
    let max_x = xs.iter().copied().fold(f64::MIN, f64::max);
    let min_x = xs.iter().copied().fold(f64::MAX, f64::min);

    if max_x > end_x + EPS {
        failures.push(format!(
            "{name}: road s-range ends at {end_x:.2}m < furthest actor x {max_x:.2}m"
        ));
    }
    if min_x < start_x - EPS {
        failures.push(format!(
            "{name}: road s-range starts at {start_x:.2}m > nearest actor x {min_x:.2}m"
        ));
    }
}

/// Every actor position stays within the road surface the `.xodr` actually
/// describes: `y` within `[reference_y - (sum of right-lane widths),
/// reference_y + (sum of left-lane widths)]`, where `reference_y = n_forward
/// * lane_width`. This now includes the `LaneType::Sidewalk` strips
/// `xodr_exporter::build_lane_section` adds on both sides.
///
/// Before SW-16, `OnSidewalk` was an unbounded half-plane and the `.xodr`
/// modelled no sidewalk at all, so a crossing pedestrian could park
/// arbitrarily far off the described surface (E3, up to 10.7 m measured on
/// `pedestrian_wide_road`). The exported sidewalk width is now derived from
/// the actual trajectory excursion (`xodr_exporter::sidewalk_widths`, the
/// same trajectory-driven pattern M12 uses for road length — see that
/// function's doc comment for why a fixed width from the encoder's `OnSidewalk`
/// bound alone is not sufficient), so this check — which still exists to
/// catch e.g. a *vehicle* actor drifting off the drivable surface, since a
/// vehicle's lane coupling should never let it reach the sidewalk at all —
/// passes unweakened.
fn check_actors_stay_within_road_surface(
    name: &str,
    scenario: &Scenario,
    doc: &opendrive::core::OpenDrive,
    failures: &mut Vec<String>,
) {
    let road = &doc.road[0];
    let reference_y = road.plan_view.geometry[0].y.get::<meter>();

    let right_extent: f64 = road
        .lanes
        .lane_section
        .first()
        .right
        .iter()
        .flat_map(|r| r.lane.iter())
        .filter_map(|l| {
            l.base.choice.iter().find_map(|c| match c {
                opendrive::lane::lane_choice::LaneChoice::Width(w) => Some(w.a),
                opendrive::lane::lane_choice::LaneChoice::Border(_) => None,
            })
        })
        .sum();
    let left_extent: f64 = road
        .lanes
        .lane_section
        .first()
        .left
        .iter()
        .flat_map(|l| l.lane.iter())
        .filter_map(|l| {
            l.base.choice.iter().find_map(|c| match c {
                opendrive::lane::lane_choice::LaneChoice::Width(w) => Some(w.a),
                opendrive::lane::lane_choice::LaneChoice::Border(_) => None,
            })
        })
        .sum();

    let y_min = reference_y - right_extent;
    let y_max = reference_y + left_extent;

    for actor in &scenario.actors {
        for state in &actor.states {
            let y = state.position().y;
            if y < y_min - EPS || y > y_max + EPS {
                failures.push(format!(
                    "{name}: actor '{}' y={y:.2} outside road surface [{y_min:.2}, {y_max:.2}]",
                    actor.id,
                ));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// .svg: parses as XML, viewBox contains every actor marker
// ---------------------------------------------------------------------------

/// `(x, y, width, height)` from an `<svg viewBox="...">` attribute, plus the
/// `(cx, cy)` of every `<circle>` in the document (vehicles, pedestrians,
/// and legend markers alike — the legend is drawn inside the same fixed
/// canvas, so it is a legitimate part of "every marker this document
/// draws").
#[allow(clippy::type_complexity)]
fn parse_svg_markers(svg: &str, label: &str) -> ((f64, f64, f64, f64), Vec<(f64, f64)>) {
    use quick_xml::events::Event;
    use quick_xml::reader::Reader;

    let mut reader = Reader::from_str(svg);
    let mut view_box = None;
    let mut circles = Vec::new();

    loop {
        let event = reader
            .read_event()
            .unwrap_or_else(|e| panic!("{label}: svg did not parse as XML: {e}"));
        match event {
            Event::Eof => break,
            Event::Start(e) | Event::Empty(e) => {
                let local = e.local_name();
                let local = local.as_ref();
                if local == "svg" && view_box.is_none() {
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == "viewBox" {
                            let value = attr.value.into_owned();
                            let nums: Vec<f64> = value
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            assert_eq!(
                                nums.len(),
                                4,
                                "{label}: viewBox should have 4 numbers, got '{value}'"
                            );
                            view_box = Some((nums[0], nums[1], nums[2], nums[3]));
                        }
                    }
                } else if local == "circle" {
                    let mut cx = None;
                    let mut cy = None;
                    for attr in e.attributes().flatten() {
                        let value = attr.value.into_owned();
                        match attr.key.as_ref() {
                            "cx" => cx = value.parse::<f64>().ok(),
                            "cy" => cy = value.parse::<f64>().ok(),
                            _ => {}
                        }
                    }
                    if let (Some(cx), Some(cy)) = (cx, cy) {
                        circles.push((cx, cy));
                    }
                }
            }
            _ => {}
        }
    }

    let view_box = view_box.unwrap_or_else(|| panic!("{label}: svg has no <svg viewBox=...>"));
    (view_box, circles)
}

/// The `.svg` parses as well-formed XML, and every actor/legend marker
/// (`<circle cx cy>`) drawn onto it falls inside the declared `viewBox`.
fn check_svg_viewbox_contains_actor_markers(name: &str, svg: &str) {
    let ((vb_x, vb_y, vb_w, vb_h), circles) = parse_svg_markers(svg, name);
    assert!(
        !circles.is_empty(),
        "{name}: svg has no <circle> markers to check"
    );

    for (cx, cy) in circles {
        assert!(
            cx >= vb_x - EPS && cx <= vb_x + vb_w + EPS,
            "{name}: marker cx={cx} outside viewBox x-range [{vb_x}, {}]",
            vb_x + vb_w
        );
        assert!(
            cy >= vb_y - EPS && cy <= vb_y + vb_h + EPS,
            "{name}: marker cy={cy} outside viewBox y-range [{vb_y}, {}]",
            vb_y + vb_h
        );
    }
}

// ---------------------------------------------------------------------------
// The corpus sweep: generate each example once, run every check on it
// ---------------------------------------------------------------------------

/// Every solvable example is generated once, exported to `.xosc`, `.xodr` and
/// `.svg`, and each artifact passes its checks: `.xosc` XSD validation and
/// round-trip with every trajectory vertex preserved; `.xodr` structure,
/// road length and road surface; `.svg` markers inside the `viewBox`. Each
/// failure message names the example and the check.
///
/// The `.xosc` is the file that the CLI writes (`src/main.rs`), with the
/// `<LogicFile>` of the `.xodr`.
#[test]
fn every_example_exports_valid_artifacts() {
    let mut failures = Vec::new();
    for (name, spec) in common::solvable_examples() {
        let (scenario, spec) = common::generate_spec_with_spec(spec);
        let xosc = export_scenario_to_xosc_with_road_file(&scenario, XODR_FILE)
            .unwrap_or_else(|e| panic!("{name}: xosc export failed: {e}"));
        let svg = export_scenario_to_svg(&scenario)
            .unwrap_or_else(|e| panic!("{name}: svg export failed: {e}"));
        let xodr = xodr_for(&scenario, &spec, name);

        if let Err(msg) = validate_against_xsd(&xosc, name) {
            failures.push(format!("{name}: xosc XSD validation: {msg}"));
        }
        check_xosc_round_trip(name, &scenario, &xosc, &xodr);
        check_xodr_structure(name, &xodr);
        if scenario.road.as_straight().is_some() {
            check_xodr_road_length_covers_trajectories(name, &scenario, &xodr, &mut failures);
            check_actors_stay_within_road_surface(name, &scenario, &xodr, &mut failures);
        } else {
            check_junction_positions_on_xodr_roads(name, &xosc, &xodr, &mut failures);
        }
        check_svg_viewbox_contains_actor_markers(name, &svg);
    }
    assert!(
        failures.is_empty(),
        "{} check failures:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

// ---------------------------------------------------------------------------
// JSON: the physical side of the second actor (SWA-01, D1 (a))
// ---------------------------------------------------------------------------

/// The side of the second actor relative to the ego, from the world positions of the exported
/// JSON at the first and the last step: `1` is on the left of the ego, `-1` on the right, `0`
/// in the lane of the ego (`|dy|` is not more than half a lane width).
///
/// The expected signs are fixed values. They come from the file name of the example and from
/// the OpenDRIVE convention: the `t` axis is positive to the left of the reference line (ASAM
/// OpenDRIVE, §8.3). `pedestrian_crossing` names no side. Its header gives the CRUISE row
/// `approach_lat_crossing_traffic_area_from_right`. The ego of each row drives on `road_fwd`
/// in `+x`, thus its left is `+y`.
#[test]
fn second_actor_is_on_the_side_that_the_example_names() {
    // (example, second actor, side at the first step, side at the last step)
    let rows: [(&str, &str, i8, i8); 7] = [
        ("cut_in_left.yaml", "npc", 1, 0),
        ("cut_in_right.yaml", "npc", -1, 0),
        ("cut_in_right_bicycle.yaml", "npc", -1, 0),
        ("exit_lead_left.yaml", "lead", 0, 1),
        ("exit_lead_right.yaml", "lead", 0, -1),
        ("pedestrian_crossing.yaml", "pedestrian", -1, 1),
        ("pedestrian_crossing_from_left.yaml", "pedestrian", 1, -1),
    ];
    let mut failures = Vec::new();
    for (name, other, first, last) in rows {
        let scenario = common::generate_example(name);
        let half_lane = scenario
            .road
            .as_straight()
            .expect("a straight road")
            .lane_width
            / 2.0;
        let json = serde_json::to_value(&scenario).expect("the scenario serialises to JSON");
        let world_y = |id: &str, last: bool| -> f64 {
            let actor = json["actors"]
                .as_array()
                .expect("`actors` is an array")
                .iter()
                .find(|a| a["id"] == id)
                .unwrap_or_else(|| panic!("{name}: no actor `{id}` in the JSON"));
            let states = actor["states"].as_array().expect("`states` is an array");
            let state = if last { states.last() } else { states.first() };
            state.expect("at least one state")["cartesian"]["position"]["y"]
                .as_f64()
                .expect("`cartesian.position.y` is a number")
        };
        let side = |last: bool| -> i8 {
            let dy = world_y(other, last) - world_y("ego", last);
            if dy > half_lane {
                1
            } else if dy < -half_lane {
                -1
            } else {
                0
            }
        };
        let actual = (side(false), side(true));
        if actual != (first, last) {
            failures.push(format!(
                "{name}: `{other}` relative to the ego at the first and the last step is \
                 {actual:?}, expected ({first}, {last}) (1 = left, -1 = right, 0 = same lane)"
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}
