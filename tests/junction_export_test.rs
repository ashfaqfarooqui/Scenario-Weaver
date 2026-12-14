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
use opendrive::road::Road;
use scenario_weaver::dsl::types::{RoadSpec, TJunctionSpec};
use scenario_weaver::scenario::model::{
    Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
};
use scenario_weaver::{
    export_scenario_to_gif, export_scenario_to_openlabel, export_scenario_to_svg,
    export_scenario_to_xodr, export_scenario_to_xosc,
};
use uom::si::length::meter;

const LANE_WIDTH: f64 = 3.5;
const TOL: f64 = 1e-9;

fn junction_xodr() -> OpenDrive {
    let scenario = Scenario::new(
        "crossing_conflict".to_string(),
        0.1,
        5.0,
        RoadSpec::TJunction(TJunctionSpec {
            lane_width: LANE_WIDTH,
            corner: 2.0,
            arm_length: 50.0,
        }),
    );
    // The exporter reads `rules:` and `max_velocity` of the spec; the road comes
    // from the scenario above.
    let spec = common::parse_example("crossing_left_turn_after_straight.yaml");
    let xodr = export_scenario_to_xodr(&scenario, &spec).expect("junction XODR");
    common::artifacts::assert_valid_xodr(&xodr, "t_junction");
    OpenDrive::from_xml_str(&xodr).expect("the junction XODR parses")
}

fn road_by_id<'a>(doc: &'a OpenDrive, id: &str) -> &'a Road {
    doc.road
        .iter()
        .find(|r| r.id == id)
        .unwrap_or_else(|| panic!("no road {id}"))
}

/// The lateral position `t` of the centre of lane `lane`: -w/2 for lane -1, w/2 for lane +1.
fn lane_t(lane: i64) -> f64 {
    lane.signum() as f64 * LANE_WIDTH / 2.0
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
    assert_eq!(connecting.len(), 6, "a connecting road for each path");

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
                common::artifacts::xodr_world(road, end, lane_t(-1)),
                common::artifacts::xodr_world(other, contact_s(other, contact), lane_t(other_lane)),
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
            common::artifacts::xodr_world(incoming, s_incoming, lane_t(link.from)),
            common::artifacts::xodr_world(road, 0.0, lane_t(link.to)),
            link.from < 0,
        );
    }
}

/// A junction scenario with one actor that stands on the stem, as the solver cannot make
/// one yet. The actor is small, so the lanes alone fix the bounds of the drawing.
fn junction_scenario() -> Scenario {
    let mut scenario = Scenario::new(
        "crossing_conflict".to_string(),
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

/// The road surface of the SVG as `(x0, y0, x1, y1)`.
fn road_surface(svg: &str) -> (f64, f64, f64, f64) {
    let surface = "fill=\"#2A2A2A\"";
    let rect_start = svg[..svg.find(surface).expect("the road surface")]
        .rfind("<rect")
        .expect("a rect");
    let rect = &svg[rect_start..];
    let (x0, y0) = (attribute(rect, "<rect", "x"), attribute(rect, "<rect", "y"));
    let x1 = x0 + attribute(rect, "<rect", "width");
    let y1 = y0 + attribute(rect, "<rect", "height");
    (x0, y0, x1, y1)
}

/// Every point of the twelve lane outlines of the SVG of a junction, as `(x, y)`: six arm
/// lanes and six connecting lanes.
fn lane_points(svg: &str) -> Vec<(f64, f64)> {
    let lane_paths: Vec<&str> = svg
        .split("<path ")
        .skip(1)
        .map(|chunk| chunk.split("/>").next().expect("an element"))
        .filter(|element| element.contains("id=\"lane_"))
        .collect();
    assert_eq!(lane_paths.len(), 12, "one path for each lane");
    let mut points = Vec::new();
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
        points.extend(numbers.chunks(2).map(|point| (point[0], point[1])));
    }
    points
}

/// The SVG of a junction draws one outline for each of the twelve lanes of the T-junction. The
/// view holds the actors and the conflict zones only, so the outlines go beyond it: the group of
/// the outlines has the clip path `road_clip`, and that path is the road surface.
#[test]
fn junction_svg_clips_the_lane_outlines_to_the_road_surface() {
    let svg = export_scenario_to_svg(&junction_scenario()).expect("junction SVG");
    assert!(!lane_points(&svg).is_empty(), "twelve lane outlines");
    assert!(
        svg.contains("<g clip-path=\"url(#road_clip)\" id=\"lane_markings\">"),
        "the lane outlines have no clip path"
    );
    let clip = svg
        .split("<clipPath id=\"road_clip\">")
        .nth(1)
        .and_then(|rest| rest.split("</clipPath>").next())
        .expect("the clip path");
    let (x0, y0, x1, y1) = road_surface(&svg);
    let clip_box = (
        attribute(clip, "<rect", "x"),
        attribute(clip, "<rect", "y"),
        attribute(clip, "<rect", "x") + attribute(clip, "<rect", "width"),
        attribute(clip, "<rect", "y") + attribute(clip, "<rect", "height"),
    );
    assert_eq!(clip_box, (x0, y0, x1, y1));
}

/// The junction keeps one scale on both axes, so the view is narrower than the wide road area
/// on one axis. It must be in the middle of the area: the box of the trajectory points has its
/// centre at the centre of the road surface. The one actor of this scenario fixes the bounds.
#[test]
fn junction_svg_centres_the_actors_on_the_road_surface() {
    let svg = export_scenario_to_svg(&junction_scenario()).expect("junction SVG");
    let (x0, y0, x1, y1) = road_surface(&svg);
    let trajectories = svg
        .split("id=\"trajectories\"")
        .nth(1)
        .and_then(|rest| rest.split("</g>").next())
        .expect("the trajectories group");
    let points: Vec<(f64, f64)> = trajectories
        .split("<circle ")
        .skip(1)
        .map(|circle| {
            let circle = format!("<circle {circle}");
            (
                attribute(&circle, "<circle", "cx"),
                attribute(&circle, "<circle", "cy"),
            )
        })
        .collect();
    assert_eq!(points.len(), 3, "one point for each step");
    let (lo_x, hi_x) = points.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
        (lo.min(p.0), hi.max(p.0))
    });
    let (lo_y, hi_y) = points.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
        (lo.min(p.1), hi.max(p.1))
    });
    let (dx, dy) = (
        (lo_x + hi_x) / 2.0 - (x0 + x1) / 2.0,
        (lo_y + hi_y) / 2.0 - (y0 + y1) / 2.0,
    );
    assert!(
        dx.abs() < 1.0 && dy.abs() < 1.0,
        "the actors x {lo_x}..{hi_x}, y {lo_y}..{hi_y} are off the centre of the road surface \
         x {x0}..{x1}, y {y0}..{y1} by ({dx}, {dy}) px"
    );
}

/// A junction has no TTC and no distance along a lane. The metrics line of the SVG shows the
/// PET, as the GIF overlay does.
#[test]
fn junction_svg_metrics_line_shows_pet_not_ttc() {
    let svg = export_scenario_to_svg(&junction_scenario()).expect("junction SVG");
    let metrics = svg
        .split("id=\"metrics\"")
        .nth(1)
        .and_then(|rest| rest.split("</g>").next())
        .expect("the metrics group");
    assert!(metrics.contains("PET: "), "no PET in {metrics}");
    assert!(!metrics.contains("Min TTC"), "a TTC in {metrics}");
    assert!(!metrics.contains("Min Distance"), "a distance in {metrics}");
}

/// A solved `crossing_conflict` has two paths that cross. The SVG draws the zone of each path
/// as an element `conflict_zone_<path>` and has a legend row for it. The straight road
/// has no zone element and no legend row.
#[test]
fn junction_svg_draws_the_conflict_zone_of_each_crossing_path() {
    let yaml = std::fs::read_to_string("examples/crossing_left_turn_after_straight.yaml")
        .expect("the example");
    let svg = export_scenario_to_svg(&scenario_weaver::generate_single_scenario(&yaml).unwrap())
        .expect("junction SVG");
    assert_eq!(svg.matches("id=\"conflict_zone_").count(), 2);
    assert!(svg.contains("Conflict zone"));

    let yaml = std::fs::read_to_string("examples/cut_in_left.yaml").expect("the example");
    let svg = export_scenario_to_svg(&scenario_weaver::generate_single_scenario(&yaml).unwrap())
        .expect("straight SVG");
    assert!(!svg.contains("conflict_zone"));
    assert!(!svg.contains("Conflict zone"));
}

/// A junction writes a GIF and an OpenLABEL file. The GIF has more than one frame. The
/// OpenLABEL file has the schema version 1.0.0 and the junction tag `IntersectionTJunction`.
/// The unit test `test_t_junction_tags_are_the_junction_and_the_turn_of_each_path` in
/// `src/scenario/openlabel_exporter.rs` checks the full tag set.
#[test]
fn gif_and_openlabel_export_a_junction() {
    let scenario = junction_scenario();

    let bytes = export_scenario_to_gif(&scenario).expect("the GIF of a junction");
    let mut decoder = gif::DecodeOptions::new()
        .read_info(bytes.as_slice())
        .expect("a GIF");
    let mut frames = 0;
    while decoder.read_next_frame().expect("a frame").is_some() {
        frames += 1;
    }
    assert!(frames > 1, "the GIF has {frames} frame(s)");

    let json = export_scenario_to_openlabel(&scenario).expect("the OpenLABEL of a junction");
    let file: serde_json::Value = serde_json::from_str(&json).expect("JSON");
    let openlabel = &file["openlabel"];
    assert_eq!(openlabel["metadata"]["schema_version"], "1.0.0");
    let tags = openlabel["tags"].as_object().expect("a tags object");
    assert!(
        tags.contains_key("IntersectionTJunction"),
        "the tags are {:?}",
        tags.keys().collect::<Vec<_>>()
    );
}

/// A `crossing_conflict` spec that solves, with a duration long enough for the ego to leave the
/// junction by the north arm.
const CROSSING_CONFLICT_YAML: &str = r#"
scenario_type: crossing_conflict
time_step: 0.25
duration: 12.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 1.0 }
behavior: { first: npc, second: ego }
actors:
  - id: ego
    role: ego
    path: left_turn
    distance_to_zone: [8.0, 15.0]
    initial_speed: [5.0, 7.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    path: straight_sb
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

/// The XOSC of a solved `crossing_conflict` scenario puts each vertex on the road of its path at
/// that `s` (D2 b): the ego drives the stem (road 1), the left-turn connecting road (4) and
/// the north arm (3); the NPC drives the north arm (3), the south-bound connecting road (6)
/// and the south arm (2). The ids are those of the junction XODR (`T_JUNCTION_ROADS`). The
/// straight `lane_position` writes road `0` for every vertex and fails this test.
#[test]
fn junction_xosc_names_the_roads_of_each_path_in_order() {
    let scenario =
        scenario_weaver::generate_single_scenario(CROSSING_CONFLICT_YAML).expect("the spec solves");
    let xosc = export_scenario_to_xosc(&scenario).expect("junction XOSC");
    common::artifacts::assert_valid_xosc(&xosc, &scenario, "crossing_conflict");
    assert_eq!(
        roads_of_trajectories(&xosc),
        [
            ("ego".to_string(), vec!["1".into(), "4".into(), "3".into()]),
            ("npc".to_string(), vec!["3".into(), "6".into(), "2".into()]),
        ]
    );
}

/// The legend must not hide a drawn point. For each example, the box of the trajectory points
/// (the dots and the violation rings) does not overlap the legend rectangle. On
/// `crossing_left_turn_after_straight_pet_violate` the junction view fills the road area, and the legend once
/// covered the end of the ego trajectory.
#[test]
fn svg_legend_does_not_cover_a_trajectory_point() {
    for name in [
        "crossing_left_turn_after_straight_pet_violate",
        "cut_in_left",
    ] {
        let yaml = std::fs::read_to_string(format!("examples/{name}.yaml")).expect("the example");
        let scenario = scenario_weaver::generate_single_scenario(&yaml).expect("the example");
        let svg = export_scenario_to_svg(&scenario).expect("SVG");

        let legend = svg.split("id=\"legend\"").nth(1).expect("the legend group");
        let rect = legend.split("/>").next().expect("the legend rectangle");
        // Match ` x="` with the space: `rx="` also ends in `x="`.
        let value = |name: &str| -> f64 {
            rect.split(&format!(" {name}=\""))
                .nth(1)
                .and_then(|rest| rest.split('"').next())
                .and_then(|text| text.parse().ok())
                .unwrap_or_else(|| panic!("{name} of the legend rectangle in {rect}"))
        };
        let (lx0, ly0) = (value("x"), value("y"));
        let (lx1, ly1) = (lx0 + value("width"), ly0 + value("height"));

        let trajectories = svg
            .split("id=\"trajectories\"")
            .nth(1)
            .and_then(|rest| rest.split("</g>").next())
            .expect("the trajectories group");
        let mut checked = 0;
        for circle in trajectories.split("<circle ").skip(1) {
            let circle = format!("<circle {circle}");
            let (cx, cy, r) = (
                attribute(&circle, "<circle", "cx"),
                attribute(&circle, "<circle", "cy"),
                attribute(&circle, "<circle", "r"),
            );
            let overlaps = cx + r > lx0 && cx - r < lx1 && cy + r > ly0 && cy - r < ly1;
            assert!(
                !overlaps,
                "{name}: the point ({cx}, {cy}) is under the legend x {lx0}..{lx1}, y {ly0}..{ly1}"
            );
            checked += 1;
        }
        assert!(checked > 0, "{name}: no trajectory point");

        // The road area ends before the legend, and no lane line goes beyond the road area.
        let (_, _, road_right, _) = road_surface(&svg);
        assert!(
            lx0 >= road_right,
            "{name}: the legend starts at {lx0}, inside the road"
        );
        for line in svg.split("<line ").skip(1) {
            let x2 = attribute(&format!("<line {line}"), "<line", "x2");
            assert!(
                x2 <= road_right,
                "{name}: a line ends at {x2}, beyond {road_right}"
            );
        }
    }
}

/// The SVG draws each vehicle at the first and the last step, and also at a fixed time
/// interval between them. A lane change in the middle of `cut_in_left` shows as a turned
/// rectangle of the NPC. The intermediate rectangles are in the group `trail_<actor id>`.
#[test]
fn svg_draws_the_npc_between_the_first_and_the_last_step() {
    let yaml = std::fs::read_to_string("examples/cut_in_left.yaml").expect("the example");
    let scenario = scenario_weaver::generate_single_scenario(&yaml).expect("the example");
    let svg = export_scenario_to_svg(&scenario).expect("SVG");

    let trail = svg
        .split("id=\"trail_npc\"")
        .nth(1)
        .and_then(|rest| rest.split("</g>").next())
        .expect("the trail group of the NPC");
    // The example lasts 10 s and the interval is 2 s: the steps at 2, 4, 6 and 8 s.
    assert_eq!(trail.matches("<polygon").count(), 4);

    let ego_trail = svg
        .split("id=\"trail_ego\"")
        .nth(1)
        .and_then(|rest| rest.split("</g>").next())
        .expect("the trail group of the ego");
    assert_eq!(ego_trail.matches("<polygon").count(), 4);
}

/// Two actors that end near each other must not have end labels that cover each other. The box of
/// a label is estimated from the font size and the text length. On `cut_in_left` the labels of
/// the ego and the NPC once overlapped at the end of the trajectories.
#[test]
fn svg_end_labels_do_not_overlap() {
    for name in [
        "cut_in_left",
        "crossing_left_turn_after_straight_pet_violate",
    ] {
        let yaml = std::fs::read_to_string(format!("examples/{name}.yaml")).expect("the example");
        let scenario = scenario_weaver::generate_single_scenario(&yaml).expect("the example");
        let svg = export_scenario_to_svg(&scenario).expect("SVG");

        let mut boxes: Vec<(String, f64, f64, f64, f64)> = Vec::new();
        for text in svg.split("<text ").skip(1) {
            let text = format!("<text {text}");
            let content = text
                .split('>')
                .nth(1)
                .and_then(|rest| rest.split('<').next())
                .expect("the text content")
                .trim();
            if !content.contains("(t=") {
                continue;
            }
            // The space before the name: `font-family="` also ends in `y="`.
            let x = attribute(&text, "<text", " x");
            let y = attribute(&text, "<text", " y");
            let size = attribute(&text, "<text", "font-size");
            // Bold Arial: about 0.6 em for each character. The anchor is the middle.
            let width = content.chars().count() as f64 * 0.6 * size;
            boxes.push((
                content.to_string(),
                x - width / 2.0,
                y - size,
                x + width / 2.0,
                y,
            ));
        }
        let ends: Vec<_> = boxes.iter().filter(|b| !b.0.contains("(t=0)")).collect();
        assert!(ends.len() >= 2, "{name}: fewer than two end labels");
        for (i, a) in ends.iter().enumerate() {
            for b in &ends[i + 1..] {
                let overlap = a.1 < b.3 && b.1 < a.3 && a.2 < b.4 && b.2 < a.4;
                assert!(!overlap, "{name}: the labels {} and {} overlap", a.0, b.0);
            }
        }
    }
}
