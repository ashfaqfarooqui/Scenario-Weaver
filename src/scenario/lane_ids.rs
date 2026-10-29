//! Shared lane-id mapping between the `.xosc` and `.xodr` exporters.
//!
//! The two artifacts must refer to the same physical lane by the same id, but
//! they use different conventions:
//!
//! - The scenario's internal lane index (`State::cartesian::lane`, 0-based,
//!   derived from `py`) is direction-independent:
//!   `py = lane*lane_width + lane_width/2` regardless of whether that lane
//!   carries forward or backward traffic (see `cartesian.rs`).
//! - OpenDRIVE ids are split by direction relative to the road's reference
//!   line: forward lanes (`RoadSpec::lane_directions[i] == 1`) are numbered
//!   with negative ids on the right, backward lanes (`== -1`) with positive
//!   ids on the left, each counted outermost-first within its side.
//!
//! `xodr_exporter::build_lane_section` performs this exact assignment when it
//! builds the `<road><lanes><laneSection>`'s `<right>`/`<left>` lists. This
//! function is the single source of truth for the mapping, so the `.xosc`
//! `LanePosition` elements this crate emits cannot disagree with the `.xodr`
//! lane ids describing the same road. `RoadSpec::validate` guarantees
//! `lane_directions` is a single forward-then-backward block, which is what
//! makes the assignment well-defined.
//!
//! `xodr_exporter::build_lane_section` calls this function directly rather
//! than recomputing the mapping with its own counters, so the two files
//! cannot drift apart again.

use std::collections::BTreeMap;

use crate::dsl::types::{RoadSpec, StraightRoadSpec, TJunctionSpec};
use crate::road::{compile, LaneDef, LaneGraph, LaneId, RoadError, RoadNetwork, Segment};
use crate::scenario::model::Scenario;
use crate::scenario::xodr_exporter::compute_road_geometry;

/// The OpenDRIVE road id of the straight road. The XODR of a straight road has
/// exactly one `<road>` (`xodr_exporter::export_to_xodr` pushes a single
/// `Road { id: "0", .. }`), so this is a crate-wide constant rather than
/// something derived per scenario. A junction XODR has the roads of
/// [`JunctionLayout`] instead.
pub const XODR_ROAD_ID: &str = "0";

/// Map a scenario's 0-based lane index (as carried on `State::cartesian::lane`)
/// to the OpenDRIVE lane id that identifies the same physical lane in the
/// companion `.xodr` file.
///
/// Mirrors `xodr_exporter::build_lane_section`'s id assignment exactly:
/// forward lanes get ids `-n_forward, ..., -1` in index order; backward lanes
/// get ids `1, 2, ...` in index order.
///
/// An out-of-range `lane` index (which `RoadSpec::validate` plus the solver's
/// derivation of `lane` from `py` should never produce) falls back to the
/// outermost lane on the side implied by `RoadSpec::get_lane_direction`,
/// rather than panicking.
// Not API (D7): `pub` and hidden only for the test oracle. User:
// `tests/artifact_validation_test.rs` (`xodr_driving_lane_ids_match_lane_ids_helper`).
#[doc(hidden)]
#[must_use]
pub fn lane_index_to_xodr_id(road: &StraightRoadSpec, lane: usize) -> i64 {
    let n_forward: i64 = road
        .lane_directions
        .iter()
        .filter(|&&d| d == 1)
        .count()
        .try_into()
        .unwrap_or(i64::MAX);
    let mut right_id = -n_forward;
    let mut left_id = 1_i64;

    for (i, &direction) in road.lane_directions.iter().enumerate() {
        let assigned = if direction == 1 {
            let id = right_id;
            right_id += 1;
            id
        } else {
            let id = left_id;
            left_id += 1;
            id
        };
        if i == lane {
            return assigned;
        }
    }

    if road.get_lane_direction(lane) == 1 {
        -1
    } else {
        1
    }
}

/// The id of the one `<junction>` of a junction XODR.
pub(crate) const XODR_JUNCTION_ID: &str = "100";

/// A position on one lane of the XODR: the road id, the lane id and `s` on the reference line
/// of that road. This is the content of an OpenSCENARIO `LanePosition`.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct XodrLanePosition {
    pub road_id: String,
    pub lane_id: i64,
    pub s: f64,
}

/// The map from a lane of the lane graph to the lanes of the XODR, for each road form.
#[derive(Debug)]
pub(crate) enum XodrMap {
    /// The straight road: one XODR road, [`XODR_ROAD_ID`], that starts at `start_x`.
    Straight {
        road: StraightRoadSpec,
        start_x: f64,
    },
    /// The T-junction: the roads of [`JunctionLayout`].
    Junction(JunctionLayout),
}

impl XodrMap {
    /// The map of the road of `scenario`.
    ///
    /// # Errors
    /// The [`RoadError`] of the road compiler for a junction that does not compile.
    pub fn new(scenario: &Scenario) -> Result<Self, RoadError> {
        match &scenario.road {
            RoadSpec::Straight(road) => Ok(XodrMap::Straight {
                road: road.clone(),
                start_x: compute_road_geometry(scenario).0,
            }),
            RoadSpec::TJunction(junction) => {
                Ok(XodrMap::Junction(JunctionLayout::t_junction(junction)?))
            }
        }
    }

    /// The XODR position of the point at `s` on lane `lane` of the lane graph. `s` is the
    /// distance from the start of that lane.
    ///
    /// - Straight road: the lane `"i"` is the lane index `i`. The lane id is
    ///   [`lane_index_to_xodr_id`] and `s` on the road is `s - start_x`, as the XOSC
    ///   `LanePosition` gives today.
    /// - Junction: see [`JunctionLayout::lane_position`].
    ///
    /// `None` for a lane id that the lane graph does not have.
    pub fn lane_position(&self, lane: &str, s: f64) -> Option<XodrLanePosition> {
        match self {
            XodrMap::Straight { road, start_x } => {
                let index = lane.parse::<usize>().ok().filter(|&i| i < road.num_lanes)?;
                Some(XodrLanePosition {
                    road_id: XODR_ROAD_ID.to_string(),
                    lane_id: lane_index_to_xodr_id(road, index),
                    s: s - start_x,
                })
            }
            XodrMap::Junction(layout) => layout.lane_position(lane, s),
        }
    }
}

/// The end of a road at which a link attaches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RoadEnd {
    Start,
    End,
}

/// The predecessor or the successor of a road of the junction XODR.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum RoadLink {
    /// The road ends in the junction [`XODR_JUNCTION_ID`].
    Junction,
    /// The road ends at the end `contact` of road `road_id`. Lane -1 of this road continues
    /// in lane `lane_id` of that road.
    Road {
        road_id: &'static str,
        contact: RoadEnd,
        lane_id: i64,
    },
}

/// One `<road>` of the junction XODR.
///
/// Lane -1 is the lane of the lane graph that runs along the reference line. Lane +1, if the
/// road has one, runs the other way. The reference line is the centreline of lane -1 moved
/// half a lane width to its left, thus the line between the two lanes of an arm.
#[derive(Debug, Clone)]
pub(crate) struct JunctionRoad {
    pub id: &'static str,
    pub name: &'static str,
    /// `true` for a connecting road: a road in the junction.
    pub in_junction: bool,
    pub reference: Vec<Segment>,
    pub lane_width: f64,
    pub has_left_lane: bool,
    pub predecessor: Option<RoadLink>,
    pub successor: Option<RoadLink>,
}

impl JunctionRoad {
    pub fn length(&self) -> f64 {
        self.reference.iter().map(|seg| seg.length).sum()
    }
}

/// The roads of the T-junction XODR: `(road id, name, lane -1, lane +1, in the junction)`.
/// The lane names are the lanes of [`RoadNetwork::t_junction`].
/// The rows of the complete T (roads 7 to 9) are at the end, thus roads 1 to 6 keep their ids
/// (D3 (b)).
const T_JUNCTION_ROADS: [(&str, &str, &str, Option<&str>, bool); 9] = [
    ("1", "stem", "stem_in", Some("stem_out"), false),
    ("2", "south", "south_in", Some("south_out"), false),
    ("3", "north", "north_out", Some("north_in"), false),
    ("4", "left_turn", "left_turn", None, true),
    ("5", "nb_through", "nb_through", None, true),
    ("6", "sb_through", "sb_through", None, true),
    ("7", "right_turn", "right_turn", None, true),
    ("8", "south_left", "south_left", None, true),
    ("9", "north_right", "north_right", None, true),
];

/// A link `s` closer than this to the start of a road is at the start.
const CONTACT_TOL: f64 = 1e-6;

/// The XODR roads of a junction, and the map from the lanes of its lane graph to them.
#[derive(Debug)]
pub(crate) struct JunctionLayout {
    pub roads: Vec<JunctionRoad>,
    /// The lanes of the road network, before the compiler cuts them at the zones.
    lanes: BTreeMap<LaneId, LaneDef>,
    /// For each lane of the road network: the index of its road and its XODR lane id.
    owner: BTreeMap<LaneId, (usize, i64)>,
    graph: LaneGraph,
}

impl JunctionLayout {
    /// The layout of the `t_junction` road. The geometry and the links come from the lanes
    /// of [`RoadNetwork::t_junction`], thus the XODR and the solver use the same lines and
    /// arcs.
    ///
    /// # Errors
    /// The [`RoadError`] of the road compiler.
    pub fn t_junction(spec: &TJunctionSpec) -> Result<Self, RoadError> {
        let network = RoadNetwork::t_junction(spec.lane_width, spec.corner, spec.arm_length);
        let graph = compile(&network)?;
        let RoadNetwork::Lanes(network) = network else {
            unreachable!("the T-junction preset is a lane network")
        };
        let lanes: BTreeMap<LaneId, LaneDef> = network
            .lanes
            .into_iter()
            .map(|lane| (lane.id.clone(), lane))
            .collect();

        let mut owner = BTreeMap::new();
        let mut roads = Vec::new();
        for (index, (id, name, right, left, in_junction)) in T_JUNCTION_ROADS.iter().enumerate() {
            let lane = &lanes[*right];
            owner.insert(right.to_string(), (index, -1));
            if let Some(left) = left {
                owner.insert(left.to_string(), (index, 1));
            }
            roads.push(JunctionRoad {
                id,
                name,
                in_junction: *in_junction,
                reference: lane
                    .centreline
                    .iter()
                    .map(|seg| offset_segment(seg, lane.width / 2.0))
                    .collect(),
                lane_width: lane.width,
                has_left_lane: left.is_some(),
                predecessor: None,
                successor: None,
            });
        }

        let mut layout = JunctionLayout {
            roads,
            lanes,
            owner,
            graph,
        };
        let links: Vec<_> = (0..layout.roads.len())
            .map(|index| layout.links(index))
            .collect();
        for (road, (predecessor, successor)) in layout.roads.iter_mut().zip(links) {
            road.predecessor = predecessor;
            road.successor = successor;
        }
        Ok(layout)
    }

    /// The XODR position of the point at `s` on lane `lane` of the lane graph. `s` is the
    /// distance from the start of that lane.
    ///
    /// A lane that the compiler cut at a zone is `name.k` (`crate::road::cut_at_zones`):
    /// its `s` starts after the pieces `name.0` to `name.(k-1)`. The point is the point of
    /// the lane centreline, and `s` on the road is its projection on the reference line.
    /// On an arc the two differ: the reference line has a different radius.
    ///
    /// The name of a lane of the road network before the cut is also correct: its `s` is the
    /// distance from its start. `None` for a lane id that the lane graph and the road network
    /// do not have.
    pub fn lane_position(&self, lane: &str, s: f64) -> Option<XodrLanePosition> {
        let (name, offset) = self.network_lane(lane)?;
        let (index, lane_id) = self.owner[name];
        let road = &self.roads[index];
        let point = point_on(&self.lanes[name].centreline, offset + s);
        Some(XodrLanePosition {
            road_id: road.id.to_string(),
            lane_id,
            s: project(&road.reference, point),
        })
    }

    /// The lane of the road network that holds lane `lane` of the lane graph, and the `s`
    /// of the start of `lane` on it.
    fn network_lane(&self, lane: &str) -> Option<(&str, f64)> {
        if let Some((name, _)) = self.lanes.get_key_value(lane) {
            return Some((name.as_str(), 0.0));
        }
        let (base, piece) = lane.rsplit_once('.')?;
        let piece: usize = piece.parse().ok()?;
        self.graph.lane(lane)?;
        let (name, _) = self.lanes.get_key_value(base)?;
        let mut offset = 0.0;
        for k in 0..piece {
            let before = self.graph.lane(&format!("{base}.{k}"))?;
            offset += before.centreline.iter().map(|seg| seg.length).sum::<f64>();
        }
        Some((name.as_str(), offset))
    }

    /// The predecessor and the successor of road `index`, from the successors of its lanes.
    ///
    /// - A connecting road links to the road of the lane before its lane -1 and to the road
    ///   of the lane after it.
    /// - An arm links to the junction at each end where one of its lanes has a successor or
    ///   a predecessor.
    fn links(&self, index: usize) -> (Option<RoadLink>, Option<RoadLink>) {
        let lanes_of_road: Vec<&str> = self
            .owner
            .iter()
            .filter(|(_, (road, _))| *road == index)
            .map(|(name, _)| name.as_str())
            .collect();
        let predecessor_of = |lane: &str| {
            self.lanes
                .values()
                .find(|def| def.successors.iter().any(|next| next == lane))
        };
        let length = |def: &LaneDef| def.centreline.iter().map(|seg| seg.length).sum::<f64>();

        if self.roads[index].in_junction {
            let Some(&right) = lanes_of_road.iter().find(|name| self.owner[**name].1 == -1) else {
                return (None, None);
            };
            let def = &self.lanes[right];
            let predecessor = predecessor_of(right)
                .and_then(|before| self.lane_position(&before.id, length(before)))
                .and_then(|at| self.road_link(&at));
            let successor = def
                .successors
                .first()
                .and_then(|after| self.lane_position(after, 0.0))
                .and_then(|at| self.road_link(&at));
            return (predecessor, successor);
        }

        let mut ends = Vec::new();
        for name in lanes_of_road {
            let def = &self.lanes[name];
            if !def.successors.is_empty() {
                ends.extend(self.lane_position(name, length(def)).map(|at| end_of(&at)));
            }
            if predecessor_of(name).is_some() {
                ends.extend(self.lane_position(name, 0.0).map(|at| end_of(&at)));
            }
        }
        let link = |end| ends.contains(&end).then_some(RoadLink::Junction);
        (link(RoadEnd::Start), link(RoadEnd::End))
    }

    /// The link to the road and the lane of `at`.
    fn road_link(&self, at: &XodrLanePosition) -> Option<RoadLink> {
        let road = self.roads.iter().find(|road| road.id == at.road_id)?;
        Some(RoadLink::Road {
            road_id: road.id,
            contact: end_of(at),
            lane_id: at.lane_id,
        })
    }
}

/// The end of its road that `at` is at.
fn end_of(at: &XodrLanePosition) -> RoadEnd {
    if at.s < CONTACT_TOL {
        RoadEnd::Start
    } else {
        RoadEnd::End
    }
}

/// The segment `seg` moved by `d` to its left. An arc keeps its centre: its radius changes
/// from `1/k` to `1/k - d`, thus its curvature is `k / (1 - k·d)` and its length is
/// `L·(1 - k·d)`.
fn offset_segment(seg: &Segment, d: f64) -> Segment {
    let start = seg.pose_at(0.0, d);
    let scale = 1.0 - seg.curvature * d;
    Segment::arc(
        start.x,
        start.y,
        start.heading,
        seg.length * scale,
        seg.curvature / scale,
    )
}

/// The point at `s` on a line of segments. A value of `s` past the end extends the last one.
fn point_on(line: &[Segment], s: f64) -> (f64, f64) {
    let mut start = 0.0;
    for (i, seg) in line.iter().enumerate() {
        if s <= start + seg.length || i == line.len() - 1 {
            return seg.offset_point(s - start, 0.0);
        }
        start += seg.length;
    }
    unreachable!("a lane has at least one segment")
}

/// The `s` of the projection of `point` on a line of segments.
fn project(line: &[Segment], point: (f64, f64)) -> f64 {
    let mut start = 0.0;
    for (i, seg) in line.iter().enumerate() {
        let (s, _) = seg.local(point);
        if s <= seg.length + CONTACT_TOL || i == line.len() - 1 {
            return start + s;
        }
        start += seg.length;
    }
    unreachable!("a road has at least one segment")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn road(directions: Vec<i32>) -> StraightRoadSpec {
        StraightRoadSpec {
            num_lanes: directions.len(),
            lane_width: 3.5,
            lane_directions: directions,
            road_length: None,
        }
    }

    /// `simple_bidirectional`'s road: `[1, 1, -1, -1]` — the acceptance
    /// criterion's own example, ids `-2, -1, +1, +2`.
    #[test]
    fn test_bidirectional_four_lane_ids() {
        let r = road(vec![1, 1, -1, -1]);
        assert_eq!(lane_index_to_xodr_id(&r, 0), -2);
        assert_eq!(lane_index_to_xodr_id(&r, 1), -1);
        assert_eq!(lane_index_to_xodr_id(&r, 2), 1);
        assert_eq!(lane_index_to_xodr_id(&r, 3), 2);
    }

    /// `cut_in_left`'s two-lane, all-forward road.
    #[test]
    fn test_all_forward_two_lane_ids() {
        let r = road(vec![1, 1]);
        assert_eq!(lane_index_to_xodr_id(&r, 0), -2);
        assert_eq!(lane_index_to_xodr_id(&r, 1), -1);
    }

    /// A single all-backward lane sits at id +1, not -1: direction alone
    /// determines which side of the reference line the id lands on.
    #[test]
    fn test_single_backward_lane() {
        let r = road(vec![-1]);
        assert_eq!(lane_index_to_xodr_id(&r, 0), 1);
    }

    /// The map of a T-junction at closed-form points. `w = 3.5`, `c = 2`, `arm = 50`; the
    /// left turn is a quarter arc of radius `R = 1.5·w + c` (lane graph) and its connecting
    /// road a quarter arc of radius `w + c` (the reference line, half a lane to the left).
    /// The compiler cuts the left turn at `R·asin(c / (2w + c))` into `left_turn.0` and
    /// `left_turn.1` (`src/road/mod.rs`, the T-junction test).
    #[test]
    fn test_junction_lane_positions_at_closed_form_points() {
        use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
        let (w, c, arm) = (3.5_f64, 2.0_f64, 50.0_f64);
        let r = 1.5 * w + c;
        let edge = w + c;
        let cut = r * (c / (2.0 * w + c)).asin();
        let layout = JunctionLayout::t_junction(&TJunctionSpec {
            lane_width: w,
            corner: c,
            arm_length: arm,
        })
        .expect("the T-junction compiles");

        // (lane of the lane graph, s on it, road, lane id, s on the road)
        let cases = [
            ("left_turn.0", 0.0, "4", -1, 0.0),
            (
                "left_turn.1",
                r * FRAC_PI_2 - cut,
                "4",
                -1,
                edge * FRAC_PI_2,
            ),
            (
                "left_turn.1",
                r * FRAC_PI_4 - cut,
                "4",
                -1,
                edge * FRAC_PI_4,
            ),
            ("stem_in", 20.0, "1", -1, 20.0),
            ("stem_out", 10.0, "1", 1, arm - 10.0),
            ("north_out", 0.0, "3", -1, 0.0),
            ("sb_through.0", 0.0, "6", -1, 0.0),
        ];
        for (lane, s, road_id, lane_id, s_road) in cases {
            let at = layout
                .lane_position(lane, s)
                .unwrap_or_else(|| panic!("{lane} is a lane of the lane graph"));
            assert_eq!(
                (at.road_id.as_str(), at.lane_id),
                (road_id, lane_id),
                "{lane} at s = {s}"
            );
            assert!(
                (at.s - s_road).abs() < 1e-9,
                "{lane} at s = {s}: road s {} is not {s_road}",
                at.s
            );
        }
        assert_eq!(layout.lane_position("left_turn.7", 0.0), None);
        assert_eq!(layout.lane_position("no_lane", 0.0), None);
    }

    /// On the straight road, the lane `"i"` of the lane graph maps to the id of
    /// [`lane_index_to_xodr_id`] on road [`XODR_ROAD_ID`], with `s - start_x`.
    #[test]
    fn test_straight_lane_positions_use_the_lane_index_ids() {
        let map = XodrMap::Straight {
            road: road(vec![1, 1, -1, -1]),
            start_x: -12.5,
        };
        for (lane, lane_id) in [("0", -2), ("1", -1), ("2", 1), ("3", 2)] {
            assert_eq!(
                map.lane_position(lane, 30.0),
                Some(XodrLanePosition {
                    road_id: XODR_ROAD_ID.to_string(),
                    lane_id,
                    s: 42.5,
                }),
                "lane {lane}"
            );
        }
        assert_eq!(map.lane_position("4", 0.0), None);
    }

    /// Three forward lanes then two backward: forward ids count outermost
    /// (-3) to innermost (-1); backward ids count innermost (1) to outermost
    /// (2), matching `xodr_exporter::build_lane_section`.
    #[test]
    fn test_three_forward_two_backward() {
        let r = road(vec![1, 1, 1, -1, -1]);
        assert_eq!(lane_index_to_xodr_id(&r, 0), -3);
        assert_eq!(lane_index_to_xodr_id(&r, 1), -2);
        assert_eq!(lane_index_to_xodr_id(&r, 2), -1);
        assert_eq!(lane_index_to_xodr_id(&r, 3), 1);
        assert_eq!(lane_index_to_xodr_id(&r, 4), 2);
    }
}
