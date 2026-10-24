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
use scenario_weaver::export_scenario_to_xodr;
use scenario_weaver::scenario::model::Scenario;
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
