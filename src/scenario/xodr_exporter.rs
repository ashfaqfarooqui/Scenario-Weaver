//! OpenDRIVE (.xodr) road network export
//!
//! Converts the internal `RoadSpec` into an OpenDRIVE 1.7 road network file.
//! For a straight road, the output describes a single straight road with lanes
//! matching the scenario specification. For a `t_junction` road, the output has
//! three arm roads, one connecting road for each path through the junction, and
//! one `<junction>` (see [`JunctionLayout`]). Simulators like CARLA can load this
//! alongside the companion .xosc file.

use crate::dsl::types::{RoadSpec, RulesSpec, DEFAULT_ROAD_LENGTH_PER_SECOND};
use crate::error::{Result, ScenarioGenError};
use crate::scenario::lane_ids::{
    lane_index_to_xodr_id, JunctionLayout, JunctionRoad, RoadEnd, RoadLink, XODR_JUNCTION_ID,
};
use crate::scenario::model::Scenario;
use opendrive::{
    core::{additional_data::AdditionalData, header::Header, OpenDrive},
    junction::{
        connection::Connection, contact_point::ContactPoint,
        lane_link::LaneLink as JunctionLaneLink, Junction,
    },
    lane::{
        center::Center,
        center_lane::CenterLane,
        lane_choice::LaneChoice,
        lane_link::LaneLink,
        lane_section::LaneSection,
        lane_type::LaneType,
        lanes::Lanes,
        left::Left,
        left_lane::LeftLane,
        predecessor_successor::PredecessorSuccessor as LaneEnd,
        right::Right,
        right_lane::RightLane,
        road_mark::{color::Color, type_simplified::TypeSimplified, RoadMark},
        width::Width,
        Lane,
    },
    road::{
        element_type::ElementType,
        geometry::{
            arc::Arc, geometry_type::GeometryType, line::Line, plan_view::PlanView, Geometry,
        },
        link::Link,
        predecessor_successor::PredecessorSuccessor,
        road_type::RoadType,
        road_type_e::RoadTypeE,
        speed::{MaxSpeed, Speed},
        unit::SpeedUnit,
        Road,
    },
};
use uom::si::{
    angle::radian, curvature::radian_per_meter, f64::Angle, f64::Curvature, f64::Length,
    length::meter,
};
use vec1::{vec1, Size0Error, Vec1};

/// Export a scenario to OpenDRIVE XML format
///
/// For a straight road, generates a single straight road whose lane count,
/// width, and directions match the scenario's `RoadSpec`.  The road's
/// longitudinal extent covers at least `RoadSpec::road_length` (when set) and
/// always covers every actor's observed `x` position, including negative `x`
/// from backward-direction actors (M12).
///
/// For a `t_junction` road, generates the roads of [`JunctionLayout`] and one
/// `<junction>` (see [`export_junction`]).
///
/// `rules` is the `rules:` block of the spec that made the scenario. The sidewalk
/// width and the fallback road length read it.
///
/// `max_velocity` is the top-level `max_velocity` of the spec: the speed limit
/// that the validator checks. When it is `Some(v)`, each road has
/// `<speed max="v">`. When it is `None`, the limit comes from the trajectories.
/// A straight road rounds up the fastest `|vx|` to a multiple of 5 m/s, with a
/// floor of 30 m/s. A junction road does the same with the fastest
/// `hypot(vx, vy)`.
///
/// # Errors
/// Returns an error if XML serialization fails, or if the junction road does not
/// compile.
pub fn export_to_xodr(
    scenario: &Scenario,
    rules: &RulesSpec,
    max_velocity: Option<f64>,
) -> Result<String> {
    let road = match &scenario.road {
        RoadSpec::Straight(road) => road,
        RoadSpec::TJunction(junction) => {
            return export_junction(
                scenario,
                &JunctionLayout::t_junction(junction)?,
                max_velocity,
            );
        }
    };
    let (start_x, road_length) = road_geometry(scenario, rules.road_length_per_second);

    let header = header(scenario);

    // Place the reference line at y = n_forward * lane_width so that forward
    // (right) lanes project downward into y > 0 space, matching the scenario's
    // lane coordinate formula: py = lane * lane_width + lane_width/2.
    let n_forward = road.lane_directions.iter().filter(|&&d| d == 1).count();
    let reference_y = n_forward as f64 * road.lane_width;

    let geometry = Geometry {
        s: Length::new::<meter>(0.0),
        x: Length::new::<meter>(start_x),
        y: Length::new::<meter>(reference_y),
        hdg: Angle::new::<radian>(0.0),
        length: Length::new::<meter>(road_length),
        r#type: GeometryType::Line(Line {}),
        additional_data: AdditionalData::default(),
    };

    let plan_view = PlanView {
        geometry: vec1![geometry],
        additional_data: AdditionalData::default(),
    };

    let lane_section = build_lane_section(scenario, rules.sidewalk_width)?;

    let lanes = Lanes {
        lane_offset: vec![],
        lane_section: vec1![lane_section],
        additional_data: AdditionalData::default(),
    };

    let max_speed = scenario
        .actors
        .iter()
        .flat_map(|a| a.states.iter())
        .map(|s| s.cartesian.velocity.vx.abs())
        .fold(0.0_f64, f64::max);
    let speed_limit = speed_limit(max_velocity, max_speed);

    let road = Road {
        id: "0".to_string(),
        junction: "-1".to_string(),
        length: Length::new::<meter>(road_length),
        name: Some(scenario.scenario_type.clone()),
        rule: None,
        link: None,
        r#type: vec![road_type(speed_limit)],
        plan_view,
        elevation_profile: None,
        lateral_profile: None,
        lanes,
        objects: None,
        signals: None,
        surface: None,
        railroad: None,
        additional_data: AdditionalData::default(),
    };

    let mut opendrive = OpenDrive::default();
    opendrive.header = header;
    opendrive.road.push(road);

    to_xml(&opendrive)
}

/// The `<header>` of the XODR of `scenario`.
fn header(scenario: &Scenario) -> Header {
    Header {
        rev_major: 1,
        rev_minor: 7,
        name: Some(scenario.scenario_type.clone()),
        version: Some("1.0".to_string()),
        date: Some(
            crate::scenario::model::file_date()
                .format("%Y-%m-%dT%H:%M:%S")
                .to_string(),
        ),
        vendor: Some("ScenarioWeaver".to_string()),
        ..Default::default()
    }
}

fn to_xml(opendrive: &OpenDrive) -> Result<String> {
    opendrive.to_xml_string().map_err(|e| {
        ScenarioGenError::ExtractionFailed(format!("OpenDRIVE serialization failed: {e}"))
    })
}

/// The XODR of a junction road: each road of `layout`, and one `<junction>`
/// with one `<connection>` for each connecting road.
///
/// - An arm has `junction="-1"` and a `<predecessor>` or `<successor>` of
///   `elementType="junction"` at each end that touches the junction. Its lanes
///   have no `<link>`: ASAM OpenDRIVE says to omit the lane link of a lane that
///   ends in a junction.
/// - A connecting road has `junction` set to [`XODR_JUNCTION_ID`], and a
///   `<predecessor>` and a `<successor>` of `elementType="road"` with a
///   `contactPoint`. Its lane -1 links to the lanes before and after it.
/// - Each `<connection>` has `contactPoint="start"`: each connecting road
///   starts at its incoming road. Its `<laneLink>` goes from the lane of the
///   incoming road to lane -1.
///
/// The speed limit of each road is `max_velocity` when the spec sets it. Else it
/// comes from the fastest speed of any actor, as on the straight road. A
/// junction road has no sidewalk.
fn export_junction(
    scenario: &Scenario,
    layout: &JunctionLayout,
    max_velocity: Option<f64>,
) -> Result<String> {
    let max_speed = scenario
        .actors
        .iter()
        .flat_map(|a| a.states.iter())
        .map(|s| s.cartesian.velocity.vx.hypot(s.cartesian.velocity.vy))
        .fold(0.0_f64, f64::max);
    let max_speed = speed_limit(max_velocity, max_speed);

    let mut opendrive = OpenDrive {
        header: header(scenario),
        ..Default::default()
    };
    for road in &layout.roads {
        opendrive.road.push(junction_road(road, max_speed)?);
    }

    let connections: Vec<Connection> = layout
        .roads
        .iter()
        .filter(|road| road.in_junction)
        .filter_map(|road| match &road.predecessor {
            Some(RoadLink::Road {
                road_id, lane_id, ..
            }) => Some((road, road_id, *lane_id)),
            _ => None,
        })
        .enumerate()
        .map(|(i, (road, incoming, from))| Connection {
            predecessor: None,
            successor: None,
            lane_link: vec![JunctionLaneLink { from, to: -1 }],
            connecting_road: Some(road.id.to_string()),
            contact_point: Some(ContactPoint::Start),
            id: i.to_string(),
            incoming_road: Some(incoming.to_string()),
            linked_road: None,
            r#type: None,
        })
        .collect();
    opendrive.junction.push(Junction {
        connection: Vec1::try_from_vec(connections).map_err(|_: Size0Error| {
            ScenarioGenError::ExtractionFailed("the junction has no connection".to_string())
        })?,
        priority: vec![],
        controller: vec![],
        surface: None,
        id: XODR_JUNCTION_ID.to_string(),
        main_road: None,
        name: Some(scenario.road.form().to_string()),
        orientation: None,
        s_end: None,
        s_start: None,
        r#type: None,
        additional_data: AdditionalData::default(),
    });

    to_xml(&opendrive)
}

/// One `<road>` of a junction XODR. See [`export_junction`].
fn junction_road(road: &JunctionRoad, speed_limit: f64) -> Result<Road> {
    let mut s = 0.0;
    let geometry: Vec<Geometry> = road
        .reference
        .iter()
        .map(|seg| {
            let geometry = Geometry {
                s: Length::new::<meter>(s),
                x: Length::new::<meter>(seg.start.x),
                y: Length::new::<meter>(seg.start.y),
                hdg: Angle::new::<radian>(seg.start.heading),
                length: Length::new::<meter>(seg.length),
                r#type: if seg.curvature == 0.0 {
                    GeometryType::Line(Line {})
                } else {
                    GeometryType::Arc(Arc {
                        curvature: Curvature::new::<radian_per_meter>(seg.curvature),
                    })
                },
                additional_data: AdditionalData::default(),
            };
            s += seg.length;
            geometry
        })
        .collect();
    let geometry = Vec1::try_from_vec(geometry).map_err(|_: Size0Error| {
        ScenarioGenError::ExtractionFailed(format!("road {} has no geometry", road.id))
    })?;

    let link_end = |link: &Option<RoadLink>| {
        link.as_ref().map(|link| match link {
            RoadLink::Junction => PredecessorSuccessor {
                contact_point: None,
                element_dir: None,
                element_id: XODR_JUNCTION_ID.to_string(),
                element_s: None,
                element_type: Some(ElementType::Junction),
            },
            RoadLink::Road {
                road_id, contact, ..
            } => PredecessorSuccessor {
                contact_point: Some(match contact {
                    RoadEnd::Start => ContactPoint::Start,
                    RoadEnd::End => ContactPoint::End,
                }),
                element_dir: None,
                element_id: road_id.to_string(),
                element_s: None,
                element_type: Some(ElementType::Road),
            },
        })
    };
    let link = Link {
        predecessor: link_end(&road.predecessor),
        successor: link_end(&road.successor),
        additional_data: AdditionalData::default(),
    };

    let lane_end = |link: &Option<RoadLink>| match link {
        Some(RoadLink::Road { lane_id, .. }) => vec![LaneEnd { id: *lane_id }],
        _ => vec![],
    };
    let mut right_lane = driving_lane(road.lane_width);
    if road.in_junction {
        right_lane.link = Some(LaneLink {
            predecessor: lane_end(&road.predecessor),
            successor: lane_end(&road.successor),
            additional_data: AdditionalData::default(),
        });
    }
    let left = road.has_left_lane.then(|| Left {
        lane: vec1![LeftLane {
            id: 1,
            base: driving_lane(road.lane_width),
        }],
        additional_data: AdditionalData::default(),
    });
    let mut centre = center_lane();
    if !road.has_left_lane {
        centre.lane.first_mut().base.road_mark.clear();
    }
    let lane_section = LaneSection {
        s: 0.0,
        single_side: None,
        left,
        center: centre,
        right: Some(Right {
            lane: vec1![RightLane {
                id: -1,
                base: right_lane,
            }],
            additional_data: AdditionalData::default(),
        }),
        additional_data: AdditionalData::default(),
    };

    Ok(Road {
        id: road.id.to_string(),
        junction: if road.in_junction {
            XODR_JUNCTION_ID.to_string()
        } else {
            "-1".to_string()
        },
        length: Length::new::<meter>(road.length()),
        name: Some(road.name.to_string()),
        rule: None,
        link: (link.predecessor.is_some() || link.successor.is_some()).then_some(link),
        r#type: vec![road_type(speed_limit)],
        plan_view: PlanView {
            geometry,
            additional_data: AdditionalData::default(),
        },
        elevation_profile: None,
        lateral_profile: None,
        lanes: Lanes {
            lane_offset: vec![],
            lane_section: vec1![lane_section],
            additional_data: AdditionalData::default(),
        },
        objects: None,
        signals: None,
        surface: None,
        railroad: None,
        additional_data: AdditionalData::default(),
    })
}

/// Determine the road's start `x` and `length` so that it covers at least the
/// spec's `road_length` (when set) and always covers every actor's observed
/// `x` extent, with a padding margin on both ends.
///
/// Two things this guards against:
/// - `road_length` alone must not short-circuit the trajectory-derived
///   estimate: a spec with an explicit (or `parser.rs`-defaulted) length
///   shorter than the trajectories it carries would otherwise ship that way —
///   e.g. `overtake_with_opposite` reaches `x=267.5` on a `length="3.0e2"`,
///   and `cut_in_left_optimize_max_ttc` reaches `x=303.26` on the same 300 m
///   default. The final length is `max(spec_length, trajectory_extent *
///   margin)`, so it can only grow.
/// - The geometry must not always start at `x=0`, or a backward-direction
///   actor reaching `x<0` lands at a negative `s`, outside the road's
///   `[0, length]` range. The geometry's start `x` (and therefore `s=0`) is
///   pulled back to cover the most negative observed `x`, with padding.
///
/// `pub(crate)` so `xosc_exporter::lane_position` can compute the same
/// `s = world_x - start_x` the `.xodr`'s own `s=0` uses, instead of assuming
/// `start_x == 0`.
///
/// This form uses the default `rules.road_length_per_second`. The start `x` does not
/// depend on it, and `xosc_exporter` reads only the start `x`.
pub(crate) fn compute_road_geometry(scenario: &Scenario) -> (f64, f64) {
    road_geometry(scenario, DEFAULT_ROAD_LENGTH_PER_SECOND)
}

/// [`compute_road_geometry`] with the road length per second of the scenario's rules.
/// The spec length is `road_length`, or `duration * road_length_per_second` when
/// `road_length` is `None`.
fn road_geometry(scenario: &Scenario, road_length_per_second: f64) -> (f64, f64) {
    let spec_length = scenario
        .road
        .expect_straight()
        .road_length
        .unwrap_or(scenario.duration * road_length_per_second);

    let mut bounds: Option<(f64, f64)> = None;
    for actor in &scenario.actors {
        for state in &actor.states {
            let x = state.cartesian.position.x;
            bounds = Some(match bounds {
                None => (x, x),
                Some((min_x, max_x)) => (min_x.min(x), max_x.max(x)),
            });
        }
    }

    let Some((min_x, max_x)) = bounds else {
        // No trajectory data at all: fall back to the spec/default length
        // starting at the origin, same as before.
        return (0.0, spec_length);
    };

    let span = (max_x - min_x).max(0.0);
    let margin = (span * 0.2).max(1.0);
    // The start is never after the origin: `.min(0.0)`. The margin is at least
    // 1 m, so a scenario with an actor at x = 0 starts at `-margin`, not at
    // x = 0. A scenario whose actors all stay at `x > margin` starts at x = 0.
    let start_x = (min_x - margin).min(0.0);
    let end_x = max_x + margin;
    let trajectory_length = end_x - start_x;

    (start_x, spec_length.max(trajectory_length))
}

/// Determine the (right, left) sidewalk widths needed to cover every actor's
/// observed lateral excursion off the drivable surface, floored at
/// `sidewalk_width` (`rules.sidewalk_width`).
///
/// The right sidewalk covers `py < 0`; the left covers
/// `py > num_lanes * lane_width`. `OnSidewalk`'s bound in
/// `src/solver/encoder.rs` only pins the single instant an `eventually`
/// proposition is satisfied — nothing stops the pedestrian from drifting
/// further before or after that instant — so the exporter cannot assume the
/// excursion stays within the sidewalk width and must measure it directly, the
/// same way `compute_road_geometry` measures the longitudinal extent (M12).
fn sidewalk_widths(scenario: &Scenario, sidewalk_width: f64) -> (f64, f64) {
    const MARGIN: f64 = 0.5;

    let road = scenario.road.expect_straight();
    let road_width = road.num_lanes as f64 * road.lane_width;
    let mut max_right_excess = 0.0_f64; // py < 0, magnitude of overshoot
    let mut max_left_excess = 0.0_f64; // py > road_width, magnitude of overshoot

    for actor in &scenario.actors {
        for state in &actor.states {
            let y = state.cartesian.position.y;
            if y < 0.0 {
                max_right_excess = max_right_excess.max(-y);
            } else if y > road_width {
                max_left_excess = max_left_excess.max(y - road_width);
            }
        }
    }

    (
        (max_right_excess + MARGIN).max(sidewalk_width),
        (max_left_excess + MARGIN).max(sidewalk_width),
    )
}

/// The speed limit of a road, in m/s.
///
/// `max_velocity` is the `max_velocity` of the spec, the value that the
/// validator checks. When it is `None`, the limit is `observed_max_speed`
/// rounded up to the next 5 m/s (minimum 30 m/s), so the exported limit is never
/// lower than what the trajectories require.
fn speed_limit(max_velocity: Option<f64>, observed_max_speed: f64) -> f64 {
    max_velocity.unwrap_or_else(|| ((observed_max_speed / 5.0).ceil() * 5.0).max(30.0))
}

/// Build the `<type>` element carrying the road's speed limit `limit` (m/s).
fn road_type(limit: f64) -> RoadType {
    RoadType {
        speed: Some(Speed {
            max: MaxSpeed::Limit(limit),
            unit: Some(SpeedUnit::MetersPerSecond),
        }),
        country: None,
        s: Length::new::<meter>(0.0),
        r#type: RoadTypeE::Rural,
        additional_data: AdditionalData::default(),
    }
}

/// A broken white `<roadMark>` for a driving/sidewalk lane's outer edge.
fn edge_road_mark() -> RoadMark {
    RoadMark {
        sway: vec![],
        r#type: None,
        explicit: None,
        color: Color::White,
        height: None,
        lane_change: None,
        material: None,
        s_offset: Length::new::<meter>(0.0),
        type_simplified: TypeSimplified::Broken,
        weight: None,
        width: Some(Length::new::<meter>(0.12)),
        additional_data: AdditionalData::default(),
    }
}

/// A solid yellow `<roadMark>` for the centre lane (separates opposing traffic).
fn center_road_mark() -> RoadMark {
    RoadMark {
        sway: vec![],
        r#type: None,
        explicit: None,
        color: Color::Yellow,
        height: None,
        lane_change: None,
        material: None,
        s_offset: Length::new::<meter>(0.0),
        type_simplified: TypeSimplified::Solid,
        weight: None,
        width: Some(Length::new::<meter>(0.12)),
        additional_data: AdditionalData::default(),
    }
}

/// Build the single `LaneSection` from the scenario's `RoadSpec`.
///
/// Forward lanes (`direction == 1`) become right-side lanes (IDs -1, -2, …).
/// Backward lanes (`direction == -1`) become left-side lanes (IDs +1, +2, …).
/// `RoadSpec::validate` guarantees `lane_directions` is a single
/// forward-then-backward block, which is what makes this assignment agree
/// with the scenario's `py = lane*lane_width + lane_width/2` mapping.
///
/// A `LaneType::Sidewalk` strip is added just outside the driving lanes on
/// both sides — the region `OnSidewalk` bounds its half-plane to in
/// `src/solver/encoder.rs` — so a pedestrian standing there is on something
/// the `.xodr` actually describes. Its width is
/// `max(rules.sidewalk_width, observed excursion + margin)` (see
/// [`sidewalk_widths`]): `rules.sidewalk_width` bounds where `OnSidewalk` can
/// become true, but that is a pointwise ("eventually") proposition, not an
/// "always" one, so nothing stops a pedestrian from drifting further after
/// satisfying it — the exporter widens the drawn sidewalk to cover whatever
/// the trajectory actually does, the same trajectory-driven pattern used for
/// road length.
fn build_lane_section(scenario: &Scenario, sidewalk_width: f64) -> Result<LaneSection> {
    let road = scenario.road.expect_straight();
    let (right_sidewalk_width, left_sidewalk_width) = sidewalk_widths(scenario, sidewalk_width);

    let center = center_lane();

    let mut right_lanes: Vec<RightLane> = Vec::new(); // forward (+1) → negative IDs
    let mut left_lanes: Vec<LeftLane> = Vec::new(); // backward (−1) → positive IDs

    // Id assignment goes through `lane_ids::lane_index_to_xodr_id` rather
    // than a second, hand-rolled outermost-first counter: OpenDRIVE ID -1
    // is innermost (closest to the reference line),
    // -n is outermost, and the scenario's lane 0 — at the lowest y, the
    // outermost right lane — gets the most negative ID. This is the same
    // assignment the `.xosc` exporter's `LanePosition` elements use, so the
    // two files cannot disagree about which id names which physical lane.
    for (i, &direction) in road.lane_directions.iter().enumerate() {
        let base = driving_lane(road.lane_width);
        let id = lane_index_to_xodr_id(road, i);
        if direction == 1 {
            right_lanes.push(RightLane { id, base });
        } else {
            left_lanes.push(LeftLane { id, base });
        }
    }

    // Right-side sidewalk: covers `py < 0`, i.e. one lane-width further out
    // than the outermost right (driving) lane, or -1 if there are no
    // driving lanes on the right at all.
    let right_sidewalk_id = right_lanes.first().map_or(-1, |l| l.id - 1);
    right_lanes.insert(
        0,
        RightLane {
            id: right_sidewalk_id,
            base: sidewalk_lane(right_sidewalk_width),
        },
    );

    // Left-side sidewalk: covers `py > road_width`, i.e. one lane-width
    // further out than the outermost left (driving) lane, or 1 if there are
    // no driving lanes on the left at all.
    let left_sidewalk_id = left_lanes.last().map_or(1, |l| l.id + 1);
    left_lanes.push(LeftLane {
        id: left_sidewalk_id,
        base: sidewalk_lane(left_sidewalk_width),
    });

    let left = Some(Left {
        lane: Vec1::try_from_vec(left_lanes).map_err(|_: Size0Error| {
            ScenarioGenError::ExtractionFailed("left lane list was empty".to_string())
        })?,
        additional_data: AdditionalData::default(),
    });

    let right = Some(Right {
        lane: Vec1::try_from_vec(right_lanes).map_err(|_: Size0Error| {
            ScenarioGenError::ExtractionFailed("right lane list was empty".to_string())
        })?,
        additional_data: AdditionalData::default(),
    });

    Ok(LaneSection {
        s: 0.0,
        single_side: None,
        left,
        center,
        right,
        additional_data: AdditionalData::default(),
    })
}

/// The centre lane (id 0) with a solid yellow mark.
fn center_lane() -> Center {
    Center {
        lane: vec1![CenterLane {
            id: 0,
            base: Lane {
                link: None,
                choice: vec![],
                road_mark: vec![center_road_mark()],
                material: vec![],
                speed: vec![],
                access: vec![],
                height: vec![],
                rule: vec![],
                level: Some(false),
                r#type: LaneType::None,
                additional_data: AdditionalData::default(),
            },
        }],
        additional_data: AdditionalData::default(),
    }
}

/// Build a driving lane with constant width (polynomial a=width, b=c=d=0).
fn driving_lane(lane_width: f64) -> Lane {
    Lane {
        link: None,
        choice: vec![LaneChoice::Width(Width {
            a: lane_width,
            b: 0.0,
            c: 0.0,
            d: 0.0,
            s_offset: Length::new::<meter>(0.0),
        })],
        road_mark: vec![edge_road_mark()],
        material: vec![],
        speed: vec![],
        access: vec![],
        height: vec![],
        rule: vec![],
        level: Some(false),
        r#type: LaneType::Driving,
        additional_data: AdditionalData::default(),
    }
}

/// Build a sidewalk lane of the given width (polynomial a=width, b=c=d=0).
fn sidewalk_lane(width: f64) -> Lane {
    Lane {
        link: None,
        choice: vec![LaneChoice::Width(Width {
            a: width,
            b: 0.0,
            c: 0.0,
            d: 0.0,
            s_offset: Length::new::<meter>(0.0),
        })],
        road_mark: vec![edge_road_mark()],
        material: vec![],
        speed: vec![],
        access: vec![],
        height: vec![],
        rule: vec![],
        level: Some(false),
        r#type: LaneType::Sidewalk,
        additional_data: AdditionalData::default(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{RoadSpec, StraightRoadSpec};
    use crate::scenario::model::Scenario;
    use crate::solver::encoder::SIDEWALK_WIDTH;
    use uom::si::length::meter;

    fn make_scenario(directions: Vec<i32>, road_length: Option<f64>) -> Scenario {
        Scenario::new(
            "test".to_string(),
            0.1,
            10.0,
            RoadSpec::Straight(StraightRoadSpec {
                num_lanes: directions.len(),
                lane_width: 3.5,
                lane_directions: directions,
                road_length,
            }),
        )
    }

    /// Parses the exported XML back with `opendrive` and returns
    /// `(road length, right driving lane ids, left driving lane ids)`.
    fn parse_driving_lanes(scenario: &Scenario) -> (f64, Vec<i64>, Vec<i64>) {
        let xml = export_to_xodr(scenario, &RulesSpec::default(), None).expect("export succeeded");
        let doc = OpenDrive::from_xml_str(&xml).expect("xodr parses");
        let road = &doc.road[0];
        let section = road.lanes.lane_section.first();
        let driving = |t: &LaneType| matches!(t, LaneType::Driving);
        let right = section.right.iter().flat_map(|r| r.lane.iter());
        let left = section.left.iter().flat_map(|l| l.lane.iter());
        (
            road.length.get::<meter>(),
            right
                .filter(|l| driving(&l.base.r#type))
                .map(|l| l.id)
                .collect(),
            left.filter(|l| driving(&l.base.r#type))
                .map(|l| l.id)
                .collect(),
        )
    }

    #[test]
    fn test_xodr_all_forward() {
        let (length, right, left) = parse_driving_lanes(&make_scenario(vec![1, 1], Some(200.0)));
        assert_eq!(length, 200.0);
        // Lane 0 is the outermost right lane, so it gets the most negative id.
        assert_eq!(right, vec![-2, -1]);
        assert!(left.is_empty());
    }

    #[test]
    fn test_xodr_bidirectional() {
        let (length, right, left) =
            parse_driving_lanes(&make_scenario(vec![1, 1, -1, -1], Some(400.0)));
        assert_eq!(length, 400.0);
        assert_eq!(right, vec![-2, -1]);
        assert_eq!(left, vec![1, 2]);
    }

    /// With no `road_length` and no actor states, the length is `duration * 30`
    /// (`compute_road_geometry`): 10 s gives 300 m.
    #[test]
    fn test_xodr_road_length_fallback() {
        let (length, right, _) = parse_driving_lanes(&make_scenario(vec![1, 1], None));
        assert_eq!(length, 300.0);
        assert_eq!(right, vec![-2, -1]);
    }

    /// A backward-direction actor reaching `x < 0` must stay within the
    /// exported road's `s` range (`geometry.x` .. `geometry.x + length`),
    /// not land at a negative, out-of-range `s`.
    #[test]
    fn test_xodr_negative_x_actor_stays_within_road_s_range() {
        use crate::scenario::model::{Acceleration, ActorTrajectory, Position, State, Velocity};

        let mut scenario = make_scenario(vec![1, -1], Some(100.0));
        let mut backward = ActorTrajectory::new("oncoming".to_string(), "npc".to_string());
        // Travels from x=10 down to x=-50 (backward direction).
        backward.add_state(State::new(
            0.0,
            Position::new(10.0, 5.25),
            Velocity::new(-10.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        backward.add_state(State::new(
            6.0,
            Position::new(-50.0, 5.25),
            Velocity::new(-10.0, 0.0),
            Acceleration::new(0.0, 0.0),
            1,
        ));
        scenario.add_actor(backward);

        let (start_x, length) = compute_road_geometry(&scenario);
        let end_x = start_x + length;

        assert!(
            start_x <= -50.0,
            "road must start at or before the actor's most negative x=-50.0, got start_x={start_x}"
        );
        assert!(
            end_x >= 10.0,
            "road must end at or after the actor's furthest x=10.0, got end_x={end_x}"
        );

        // The exported geometry's x must match start_x exactly (s=0 there).
        let xml = export_to_xodr(&scenario, &RulesSpec::default(), None).expect("export succeeded");
        let doc =
            opendrive::core::OpenDrive::from_xml_str(&xml).expect("xodr round-trips through parse");
        let geom_x = doc.road[0].plan_view.geometry[0]
            .x
            .get::<uom::si::length::meter>();
        assert!((geom_x - start_x).abs() < 1e-9);
    }

    /// The exported sidewalk widens to cover a pedestrian's actual
    /// lateral excursion, rather than assuming a fixed width is always
    /// enough (the encoder's `OnSidewalk` bound only pins one instant, not
    /// the whole trajectory — see `sidewalk_widths`'s doc comment).
    #[test]
    fn test_sidewalk_widths_grow_to_cover_actual_excursion() {
        use crate::scenario::model::{Acceleration, ActorTrajectory, Position, State, Velocity};

        let mut scenario = make_scenario(vec![1, 1], Some(100.0)); // road_width = 7.0
        let mut ped = ActorTrajectory::new("ped".to_string(), "pedestrian".to_string());
        // Drifts far onto the left sidewalk: road_width=7.0, y reaches 20.0.
        ped.add_state(State::new(
            0.0,
            Position::new(50.0, 8.0),
            Velocity::new(0.0, 2.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        ped.add_state(State::new(
            5.0,
            Position::new(50.0, 20.0),
            Velocity::new(0.0, 2.0),
            Acceleration::new(0.0, 0.0),
            0,
        ));
        scenario.add_actor(ped);

        let (right_width, left_width) = sidewalk_widths(&scenario, SIDEWALK_WIDTH);
        // Excess beyond road_width=7.0 is 20.0-7.0=13.0; must be covered plus margin.
        assert!(
            left_width >= 13.0,
            "left sidewalk width {left_width} must cover the 13.0m excursion"
        );
        // Right side never visited: stays at the SIDEWALK_WIDTH floor.
        assert!((right_width - SIDEWALK_WIDTH).abs() < 1e-9);
    }

    /// The `<speed max>` of every road is the spec's `max_velocity` when it is
    /// set (ASAM OpenDRIVE 1.7 `t_road_type_speed`: the `max` limit of the road),
    /// and the rounded fastest trajectory speed when it is not. The actor drives
    /// 25 m/s, above a 22 m/s limit, as in `examples/speed_limit_violation.yaml`.
    #[test]
    fn test_speed_limit_is_max_velocity_or_the_trajectory_speed() {
        use crate::dsl::types::TJunctionSpec;
        use crate::scenario::model::{Acceleration, ActorTrajectory, Position, State, Velocity};

        let straight = make_scenario(vec![1, 1], Some(100.0));
        let junction = Scenario::new(
            "crossing_conflict".to_string(),
            0.1,
            10.0,
            RoadSpec::TJunction(TJunctionSpec {
                lane_width: 3.5,
                corner: 2.0,
                arm_length: 50.0,
            }),
        );
        let cases = [
            ("straight, limit set", straight.clone(), Some(22.0), 22.0),
            ("straight, no limit", straight, None, 30.0),
            ("junction, limit set", junction.clone(), Some(22.0), 22.0),
            ("junction, no limit", junction, None, 30.0),
        ];
        for (label, mut scenario, max_velocity, expected) in cases {
            let mut car = ActorTrajectory::new("car".to_string(), "car".to_string());
            car.add_state(State::new(
                0.0,
                Position::new(10.0, 1.75),
                Velocity::new(25.0, 0.0),
                Acceleration::new(0.0, 0.0),
                0,
            ));
            scenario.add_actor(car);

            let xml = export_to_xodr(&scenario, &RulesSpec::default(), max_velocity)
                .expect("export succeeded");
            let doc = OpenDrive::from_xml_str(&xml).expect("xodr parses");
            for road in &doc.road {
                let speed = road.r#type[0].speed.as_ref().expect("a speed element");
                assert!(
                    matches!(speed.max, MaxSpeed::Limit(v) if (v - expected).abs() < 1e-9),
                    "{label}: road {} has {:?}, expected {expected}",
                    road.id,
                    speed.max
                );
            }
        }
    }

    /// `rules.sidewalk_width` sets the exported sidewalk width, and
    /// `rules.road_length_per_second` sets the fallback road length.
    #[test]
    fn test_rules_set_sidewalk_width_and_fallback_length() {
        let scenario = make_scenario(vec![1, 1], None); // duration 10 s, no actors
        let rules = RulesSpec {
            sidewalk_width: 3.0,
            road_length_per_second: 20.0,
            ..RulesSpec::default()
        };
        let xml = export_to_xodr(&scenario, &rules, None).expect("export succeeded");
        let doc = OpenDrive::from_xml_str(&xml).expect("xodr parses");
        let road = &doc.road[0];
        let section = road.lanes.lane_section.first();
        let right = section
            .right
            .iter()
            .flat_map(|r| r.lane.iter())
            .map(|l| &l.base);
        let left = section
            .left
            .iter()
            .flat_map(|l| l.lane.iter())
            .map(|l| &l.base);
        let widths: Vec<f64> = right
            .chain(left)
            .filter(|l| matches!(l.r#type, LaneType::Sidewalk))
            .flat_map(|l| l.choice.iter())
            .filter_map(|c| match c {
                LaneChoice::Width(w) => Some(w.a),
                _ => None,
            })
            .collect();
        assert_eq!(widths, vec![3.0, 3.0]);
        assert!((road.length.get::<meter>() - 200.0).abs() < 1e-9);
    }
}
