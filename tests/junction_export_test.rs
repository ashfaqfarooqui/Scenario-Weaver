//! The XODR of a `t_junction` road (SWJ-22).
//!
//! ASAM OpenDRIVE links two roads only if their reference lines meet, and a link of two
//! lanes says that a car can drive from one into the other. This file reads the exported
//! XODR back and computes, in closed form from each `<geometry>`, the lane centre at each
//! end of each link. Each linked pair of lane centres must be one point with one heading.
//! A wrong lane id, a wrong `contactPoint` or a wrong reference line moves one of the two
//! points by a lane width or more.

mod common;

use opendrive::core::OpenDrive;
use opendrive::junction::contact_point::ContactPoint;
use opendrive::road::element_type::ElementType;
use opendrive::road::geometry::geometry_type::GeometryType;
use opendrive::road::Road;
use scenario_weaver::dsl::types::{RoadSpec, RulesSpec, TJunctionSpec};
use scenario_weaver::scenario::model::{
    Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
};
use scenario_weaver::{
    export_scenario_to_gif, export_scenario_to_openlabel, export_scenario_to_svg,
    export_scenario_to_xodr, export_scenario_to_xosc,
};
use uom::si::{angle::radian, curvature::radian_per_meter, length::meter};

const LANE_WIDTH: f64 = 3.5;
const TOL: f64 = 1e-9;

fn junction_xodr() -> OpenDrive {
    let scenario = Scenario::new(
        "turn_across_path".to_string(),
        0.1,
        5.0,
        RoadSpec::TJunction(TJunctionSpec {
            lane_width: LANE_WIDTH,
            corner: 2.0,
            arm_length: 50.0,
        }),
    );
    let xodr = export_scenario_to_xodr(&scenario, &RulesSpec::default()).expect("junction XODR");
    common::artifacts::assert_valid_xodr(&xodr, "t_junction");
    OpenDrive::from_xml_str(&xodr).expect("the junction XODR parses")
}

fn road_by_id<'a>(doc: &'a OpenDrive, id: &str) -> &'a Road {
    doc.road
        .iter()
        .find(|r| r.id == id)
        .unwrap_or_else(|| panic!("no road {id}"))
}

/// The point and the heading of the centre of lane `lane` of `road` at `s`, from the line or
/// arc `<geometry>` at `s`. The centre of lane -1 is at `t = -w/2`, of lane +1 at `t = w/2`.
fn lane_centre(road: &Road, lane: i64, s: f64) -> (f64, f64, f64) {
    let geometry = road
        .plan_view
        .geometry
        .iter()
        .rev()
        .find(|g| g.s.get::<meter>() <= s + TOL)
        .expect("a geometry at s");
    let (x0, y0) = (geometry.x.get::<meter>(), geometry.y.get::<meter>());
    let h0 = geometry.hdg.get::<radian>();
    let ds = s - geometry.s.get::<meter>();
    let (x, y, h) = match &geometry.r#type {
        GeometryType::Line(_) => (x0 + ds * h0.cos(), y0 + ds * h0.sin(), h0),
        GeometryType::Arc(arc) => {
            let k = arc.curvature.get::<radian_per_meter>();
            let h = h0 + k * ds;
            (
                x0 + (h.sin() - h0.sin()) / k,
                y0 - (h.cos() - h0.cos()) / k,
                h,
            )
        }
        other => panic!("road {}: unexpected geometry {other:?}", road.id),
    };
    let t = lane.signum() as f64 * LANE_WIDTH / 2.0;
    (x - t * h.sin(), y + t * h.cos(), h)
}

/// The `s` of the end `contact` of `road`.
fn contact_s(road: &Road, contact: &ContactPoint) -> f64 {
    match contact {
        ContactPoint::Start => 0.0,
        ContactPoint::End => road.length.get::<meter>(),
    }
}

/// Assert that two lane-centre poses are one point. The headings are equal when both lanes
/// run along their reference lines or both run against them, and opposite when one of each.
fn assert_meet(what: &str, a: (f64, f64, f64), b: (f64, f64, f64), same_direction: bool) {
    let gap = (a.0 - b.0).hypot(a.1 - b.1);
    assert!(
        gap < TOL,
        "{what}: the lane centres are {gap} m apart: {a:?} and {b:?}"
    );
    let turn = if same_direction {
        0.0
    } else {
        std::f64::consts::PI
    };
    let dh = (a.2 - b.2 - turn).rem_euclid(std::f64::consts::TAU);
    assert!(
        dh < TOL || std::f64::consts::TAU - dh < TOL,
        "{what}: the headings {} and {} do not continue",
        a.2,
        b.2
    );
}

/// Each connecting road links its lane -1 to a lane of an arm at each end, and each
/// `<connection>` links a lane of its incoming road to lane -1 of its connecting road. At
/// each link the two lane centres are one point with one direction of travel.
#[test]
fn junction_xodr_links_meet_at_the_lane_centres() {
    let doc = junction_xodr();
    assert_eq!(doc.junction.len(), 1, "one <junction>");
    let junction = &doc.junction[0];
    let connecting: Vec<&Road> = doc.road.iter().filter(|r| r.junction != "-1").collect();
    assert_eq!(connecting.len(), 3, "a connecting road for each path");

    for road in &connecting {
        assert_eq!(road.junction, junction.id, "road {}", road.id);
        let lane = &road
            .lanes
            .lane_section
            .first()
            .right
            .as_ref()
            .expect("lane -1")
            .lane;
        assert_eq!(lane.len(), 1, "road {}: one lane", road.id);
        let link = lane.first().base.link.as_ref().expect("lane -1 has a link");
        let road_link = road.link.as_ref().expect("a connecting road has a link");
        for (end, linked, lanes) in [
            (0.0, &road_link.predecessor, &link.predecessor),
            (
                road.length.get::<meter>(),
                &road_link.successor,
                &link.successor,
            ),
        ] {
            let linked = linked.as_ref().expect("both ends link to a road");
            assert_eq!(linked.element_type, Some(ElementType::Road));
            let other = road_by_id(&doc, &linked.element_id);
            let contact = linked.contact_point.as_ref().expect("contactPoint");
            assert_eq!(
                lanes.len(),
                1,
                "road {}: one linked lane at s = {end}",
                road.id
            );
            let other_lane = lanes[0].id;
            assert_meet(
                &format!(
                    "road {} at s = {end} and road {} lane {other_lane}",
                    road.id, other.id
                ),
                lane_centre(road, -1, end),
                lane_centre(other, other_lane, contact_s(other, contact)),
                other_lane < 0,
            );
        }
    }

    assert_eq!(junction.connection.len(), connecting.len());
    for connection in &junction.connection {
        let incoming = road_by_id(
            &doc,
            connection.incoming_road.as_ref().expect("incomingRoad"),
        );
        let road = road_by_id(
            &doc,
            connection.connecting_road.as_ref().expect("connectingRoad"),
        );
        assert_eq!(connection.contact_point, Some(ContactPoint::Start));
        let incoming_link = incoming.link.as_ref().expect("an incoming road has a link");
        let ends: Vec<_> = [&incoming_link.predecessor, &incoming_link.successor]
            .into_iter()
            .flatten()
            .filter(|end| end.element_type == Some(ElementType::Junction))
            .collect();
        assert_eq!(
            ends.len(),
            1,
            "road {} links to the junction once",
            incoming.id
        );
        assert_eq!(ends[0].element_id, junction.id);
        // The incoming lane ends at the junction: lane -1 at the end of its road, lane +1 at
        // the start.
        assert_eq!(connection.lane_link.len(), 1);
        let link = &connection.lane_link[0];
        assert_eq!(link.to, -1);
        let s_incoming = if link.from < 0 {
            incoming.length.get::<meter>()
        } else {
            0.0
        };
        assert_meet(
            &format!("connection {}", connection.id),
            lane_centre(incoming, link.from, s_incoming),
            lane_centre(road, link.to, 0.0),
            link.from < 0,
        );
    }
}

/// A junction scenario with one actor that stands on the stem, as the solver cannot make
/// one yet. The actor is small, so the lanes alone fix the bounds of the drawing.
fn junction_scenario() -> Scenario {
    let mut scenario = Scenario::new(
        "turn_across_path".to_string(),
        0.1,
        0.2,
        RoadSpec::TJunction(TJunctionSpec {
            lane_width: LANE_WIDTH,
            corner: 2.0,
            arm_length: 50.0,
        }),
    );
    let mut ego = ActorTrajectory::new("ego".to_string(), "ego".to_string());
    for i in 0..3 {
        ego.add_state(State::new(
            0.1 * i as f64,
            Position::new(-30.0 + 0.1 * i as f64, -LANE_WIDTH / 2.0),
            Velocity::new(1.0, 0.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
    }
    scenario.add_actor(ego);
    scenario
}

/// The number attribute `name` of the first element that has `marker`.
fn attribute(svg: &str, marker: &str, name: &str) -> f64 {
    let element = svg.split(marker).nth(1).expect("the marker is in the SVG");
    let value = element
        .split(&format!("{name}=\""))
        .nth(1)
        .and_then(|rest| rest.split('"').next())
        .expect("the attribute is in the element");
    value.parse().expect("a number")
}

/// The SVG of a junction draws one outline for each of the nine lanes of the T-junction, and
/// every point of every outline is on the road surface. The bounds of the drawing must hold
/// every lane point. A drawing with the bounds of a straight road puts the arms outside.
#[test]
fn junction_svg_draws_each_lane_inside_the_road_surface() {
    let svg = export_scenario_to_svg(&junction_scenario()).expect("junction SVG");

    let surface = "fill=\"#2A2A2A\"";
    let rect_start = svg[..svg.find(surface).expect("the road surface")]
        .rfind("<rect")
        .expect("a rect");
    let rect = &svg[rect_start..];
    let (x0, y0) = (attribute(rect, "<rect", "x"), attribute(rect, "<rect", "y"));
    let x1 = x0 + attribute(rect, "<rect", "width");
    let y1 = y0 + attribute(rect, "<rect", "height");

    let lane_paths: Vec<&str> = svg
        .split("<path ")
        .skip(1)
        .map(|chunk| chunk.split("/>").next().expect("an element"))
        .filter(|element| element.contains("id=\"lane_"))
        .collect();
    assert_eq!(lane_paths.len(), 9, "one path for each lane");
    for path in lane_paths {
        let data = path
            .split("d=\"")
            .nth(1)
            .and_then(|rest| rest.split('"').next())
            .expect("path data");
        let numbers: Vec<f64> = data
            .split_whitespace()
            .filter_map(|token| token.parse().ok())
            .collect();
        assert!(numbers.len() >= 8, "a closed outline: {data}");
        for point in numbers.chunks(2) {
            let (x, y) = (point[0], point[1]);
            assert!(
                (x0 - 1e-6..=x1 + 1e-6).contains(&x) && (y0 - 1e-6..=y1 + 1e-6).contains(&y),
                "lane point ({x}, {y}) is outside the road surface x {x0}..{x1}, y {y0}..{y1}"
            );
        }
    }
}

/// GIF and OpenLABEL describe a straight road only. On a junction each gives an error that
/// names the format and the road.
#[test]
fn gif_and_openlabel_reject_a_junction() {
    let scenario = junction_scenario();
    let results = [
        ("GIF", export_scenario_to_gif(&scenario).map(|_| ())),
        (
            "OpenLABEL",
            export_scenario_to_openlabel(&scenario).map(|_| ()),
        ),
    ];
    for (format, result) in results {
        let message = result.expect_err(format).to_string();
        assert!(
            message.contains(&format!("the {format} export needs a straight road"))
                && message.contains("`t_junction`"),
            "{format}: {message}"
        );
    }
}

/// A `turn_across_path` spec that solves, with a duration long enough for the ego to leave the
/// junction by the north arm.
const TURN_ACROSS_PATH_YAML: &str = r#"
scenario_type: turn_across_path
time_step: 0.25
duration: 12.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 1.0 }
actors:
  - id: ego
    role: ego
    distance_to_zone: [8.0, 15.0]
    initial_speed: [5.0, 7.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    distance_to_zone: [5.0, 15.0]
    initial_speed: [6.0, 9.0]
    acceleration: [-3.0, 2.0]
"#;

/// The `roadId` of each `LanePosition` in the trajectory of each actor, in order, with a
/// repeat of one road folded into one entry. The XOSC has one act `<id>_trajectory_act` for
/// each actor.
fn roads_of_trajectories(xosc: &str) -> Vec<(String, Vec<String>)> {
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(xosc);
    let mut actors: Vec<(String, Vec<String>)> = Vec::new();
    loop {
        match reader.read_event().expect("the XOSC is XML") {
            Event::Start(e) | Event::Empty(e) => {
                let attribute = |name: &str| {
                    e.try_get_attribute(name)
                        .expect("well-formed attributes")
                        .map(|a| {
                            a.normalized_value(quick_xml::XmlVersion::Implicit1_0)
                                .expect("a value")
                                .into_owned()
                        })
                };
                match e.name().as_ref() {
                    "Act" => {
                        let name = attribute("name").expect("an act name");
                        actors.push((name.replace("_trajectory_act", ""), Vec::new()));
                    }
                    "LanePosition" => {
                        // The init positions come before the first act.
                        if let Some((_, roads)) = actors.last_mut() {
                            let road = attribute("roadId").expect("a road id");
                            if roads.last() != Some(&road) {
                                roads.push(road);
                            }
                        }
                    }
                    _ => {}
                }
            }
            Event::Eof => break,
            _ => {}
        }
    }
    actors
}

/// The XOSC of a solved `turn_across_path` scenario puts each vertex on the road of its path at
/// that `s` (D2 b): the ego drives the stem (road 1), the left-turn connecting road (4) and
/// the north arm (3); the NPC drives the north arm (3), the south-bound connecting road (6)
/// and the south arm (2). The ids are those of the junction XODR (`T_JUNCTION_ROADS`). The
/// straight `lane_position` writes road `0` for every vertex and fails this test.
#[test]
fn junction_xosc_names_the_roads_of_each_path_in_order() {
    let scenario =
        scenario_weaver::generate_single_scenario(TURN_ACROSS_PATH_YAML).expect("the spec solves");
    let xosc = export_scenario_to_xosc(&scenario).expect("junction XOSC");
    common::artifacts::assert_valid_xosc(&xosc, &scenario, "turn_across_path");
    assert_eq!(
        roads_of_trajectories(&xosc),
        [
            ("ego".to_string(), vec!["1".into(), "4".into(), "3".into()]),
            ("npc".to_string(), vec!["3".into(), "6".into(), "2".into()]),
        ]
    );
}
