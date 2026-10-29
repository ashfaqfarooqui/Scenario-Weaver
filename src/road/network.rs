//! The input of the road compiler.

use std::f64::consts::{FRAC_PI_2, PI};

use super::geometry::Segment;
use super::{LaneId, PathId};
use crate::dsl::types::StraightRoadSpec;

/// A road network: the input of [`super::compile`].
#[derive(Debug, Clone)]
pub(crate) enum RoadNetwork {
    /// The straight road of the YAML. It compiles to one path.
    Straight(StraightRoadSpec),
    /// Lanes made of lines and arcs, and the paths across them. The YAML gives this form only
    /// as the `t_junction` preset (D1 a1), which [`RoadNetwork::t_junction`] builds.
    Lanes(LaneNetwork),
}

/// Lanes and paths. A lane is one way: its centreline runs in the direction of travel.
#[derive(Debug, Clone)]
pub(crate) struct LaneNetwork {
    pub lanes: Vec<LaneDef>,
    pub paths: Vec<PathDef>,
}

/// One lane of a [`LaneNetwork`]. `left` and `right` are relative to the direction of travel.
#[derive(Debug, Clone)]
pub(crate) struct LaneDef {
    pub id: LaneId,
    pub centreline: Vec<Segment>,
    pub width: f64,
    pub left: Option<LaneId>,
    pub right: Option<LaneId>,
    pub successors: Vec<LaneId>,
}

/// A path: a list of lanes in the order of travel. Each lane is a successor of the lane
/// before it.
#[derive(Debug, Clone)]
pub(crate) struct PathDef {
    pub id: PathId,
    pub lanes: Vec<LaneId>,
}

impl RoadNetwork {
    /// A T-junction with right-hand traffic and one lane in each direction on each arm.
    ///
    /// - The main road runs south to north on the `y` axis. The north-bound lane has its
    ///   centre at `x = w/2`, the south-bound lane at `x = -w/2`.
    /// - The stem comes from the west on the `x` axis. The east-bound lane has its centre at
    ///   `y = -w/2`, the west-bound lane at `y = w/2`.
    /// - The junction area is `x ∈ [-w - corner, w]`, `y ∈ [-(w + corner), w + corner]`. Each
    ///   arm is `arm_length` long outside it.
    ///
    /// Paths. A left turn is a quarter arc of radius `1.5·w + corner`, a right turn a quarter
    /// arc of radius `w/2 + corner`. Each arc starts and ends on the centres of its lanes.
    /// - `left_turn`: `stem_in`, `left_turn`, `north_out`.
    /// - `straight_nb`: `south_in`, `nb_through`, `north_out`.
    /// - `straight_sb`: `north_in`, `sb_through`, `south_out`.
    /// - `right_turn`: `stem_in`, `right_turn`, `south_out`.
    /// - `south_left`: `south_in`, `south_left` (a left turn), `stem_out`.
    /// - `north_right`: `north_in`, `north_right` (a right turn), `stem_out`.
    pub fn t_junction(lane_width: f64, corner: f64, arm_length: f64) -> Self {
        let w = lane_width;
        let edge = w + corner;
        let radius = 1.5 * w + corner;
        let right_radius = w / 2.0 + corner;
        let lane =
            |id: &str, centreline: Vec<Segment>, left: Option<&str>, next: &[&str]| LaneDef {
                id: id.to_string(),
                centreline,
                width: w,
                left: left.map(str::to_string),
                right: None,
                successors: next.iter().map(|n| n.to_string()).collect(),
            };
        let line = |x, y, heading, length| vec![Segment::line(x, y, heading, length)];
        let north = FRAC_PI_2;
        let south = -FRAC_PI_2;

        let lanes = vec![
            // Stem.
            lane(
                "stem_in",
                line(-edge - arm_length, -w / 2.0, 0.0, arm_length),
                Some("stem_out"),
                &["left_turn", "right_turn"],
            ),
            lane(
                "stem_out",
                line(-edge, w / 2.0, PI, arm_length),
                Some("stem_in"),
                &[],
            ),
            // South arm.
            lane(
                "south_in",
                line(w / 2.0, -edge - arm_length, north, arm_length),
                Some("south_out"),
                &["nb_through", "south_left"],
            ),
            lane(
                "south_out",
                line(-w / 2.0, -edge, south, arm_length),
                Some("south_in"),
                &[],
            ),
            // North arm.
            lane(
                "north_in",
                line(-w / 2.0, edge + arm_length, south, arm_length),
                Some("north_out"),
                &["sb_through", "north_right"],
            ),
            lane(
                "north_out",
                line(w / 2.0, edge, north, arm_length),
                Some("north_in"),
                &[],
            ),
            // Connecting lanes in the junction area.
            lane(
                "left_turn",
                vec![Segment::arc(
                    -edge,
                    -w / 2.0,
                    0.0,
                    radius * FRAC_PI_2,
                    1.0 / radius,
                )],
                None,
                &["north_out"],
            ),
            lane(
                "nb_through",
                line(w / 2.0, -edge, north, 2.0 * edge),
                None,
                &["north_out"],
            ),
            lane(
                "sb_through",
                line(-w / 2.0, edge, south, 2.0 * edge),
                None,
                &["south_out"],
            ),
            lane(
                "right_turn",
                vec![Segment::arc(
                    -edge,
                    -w / 2.0,
                    0.0,
                    right_radius * FRAC_PI_2,
                    -1.0 / right_radius,
                )],
                None,
                &["south_out"],
            ),
            lane(
                "south_left",
                vec![Segment::arc(
                    w / 2.0,
                    -edge,
                    north,
                    radius * FRAC_PI_2,
                    1.0 / radius,
                )],
                None,
                &["stem_out"],
            ),
            lane(
                "north_right",
                vec![Segment::arc(
                    -w / 2.0,
                    edge,
                    south,
                    right_radius * FRAC_PI_2,
                    -1.0 / right_radius,
                )],
                None,
                &["stem_out"],
            ),
        ];
        let path = |id: &str, lanes: &[&str]| PathDef {
            id: id.to_string(),
            lanes: lanes.iter().map(|l| l.to_string()).collect(),
        };
        let paths = vec![
            path("left_turn", &["stem_in", "left_turn", "north_out"]),
            path("straight_nb", &["south_in", "nb_through", "north_out"]),
            path("straight_sb", &["north_in", "sb_through", "south_out"]),
            path("right_turn", &["stem_in", "right_turn", "south_out"]),
            path("south_left", &["south_in", "south_left", "stem_out"]),
            path("north_right", &["north_in", "north_right", "stem_out"]),
        ];
        RoadNetwork::Lanes(LaneNetwork { lanes, paths })
    }
}
