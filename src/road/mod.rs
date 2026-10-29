//! The road compiler: a [`RoadNetwork`] in, a [`LaneGraph`] out. No Z3.
//!
//! A path has a reference line. `s` is the distance along it, and `d` is the lateral offset
//! from it, positive to the left (D12). The straight road has two paths on the road edge
//! `y = 0`: [`STRAIGHT_FWD`] in the `+x` direction, thus `s = x` and `d = y`, and
//! [`STRAIGHT_BWD`] in the `-x` direction from `x = L`, thus `s = L - x` and `d = -y` (D8 (c)).
//! A lane is a `d` band of a path over an `s` interval.

mod geometry;
mod network;
mod zones;

use std::collections::{BTreeMap, BTreeSet};

use thiserror::Error;

pub(crate) use geometry::{Interval, Pose, Segment};
pub(crate) use network::{LaneDef, LaneNetwork, PathDef, RoadNetwork};

use crate::dsl::types::{RoadSpec, ScenarioSpec, StraightRoadSpec};

pub(crate) type LaneId = String;
pub(crate) type PathId = String;

/// The id of the path of the straight road in the `+x` direction (D14 (a)).
pub(crate) const STRAIGHT_FWD: &str = "road_fwd";

/// The id of the path of the straight road in the `-x` direction (D14 (a)).
pub(crate) const STRAIGHT_BWD: &str = "road_bwd";

/// Two connected lanes with an end point and a start point farther apart than this have a gap.
const GAP_TOL: f64 = 1e-6;

/// Lane widths that differ by less than this count as one width.
const UNIFORM_TOL: f64 = 1e-9;

/// A zone end closer than this to the end of a lane does not cut the lane.
const CUT_TOL: f64 = 1e-9;

/// The direction of travel of a lane, relative to its centreline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Direction {
    /// Travel in the direction of the centreline.
    Forward,
    /// Travel against the centreline. Only the straight road has such lanes.
    Backward,
}

/// One lane of the lane graph. `left` and `right` are relative to the centreline.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Lane {
    pub id: LaneId,
    pub centreline: Vec<Segment>,
    pub width: f64,
    pub direction: Direction,
    pub left: Option<LaneId>,
    pub right: Option<LaneId>,
    pub successors: Vec<LaneId>,
}

/// The band of one lane on a path.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct PathLane {
    pub lane: LaneId,
    pub s: Interval,
    pub d: Interval,
}

/// A path: a reference line and the lane bands across it.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Path {
    pub id: PathId,
    pub reference: Vec<Segment>,
    pub lanes: Vec<PathLane>,
}

impl Path {
    pub fn length(&self) -> f64 {
        self.reference.iter().map(|seg| seg.length).sum()
    }

    /// The world pose at `(s, d)`. The heading is the heading of the reference line at `s`.
    /// A value of `s` outside the path extends its first or its last segment.
    pub fn to_world(&self, s: f64, d: f64) -> Pose {
        let (seg, local) = self.segment_at(s);
        seg.pose_at(local, d)
    }

    /// The segment of the reference line at `s`, and `s` from the start of that segment.
    /// At the end of a segment, this is that segment, not the next one. A value of `s`
    /// outside the path gives its first or its last segment.
    pub fn segment_at(&self, s: f64) -> (&Segment, f64) {
        let mut start = 0.0;
        let last = self.reference.len() - 1;
        for (i, seg) in self.reference.iter().enumerate() {
            if s <= start + seg.length || i == last {
                return (seg, s - start);
            }
            start += seg.length;
        }
        unreachable!("a compiled path has at least one segment")
    }

    /// The `s` interval and the curvature of each segment of the reference line, in order.
    /// A line has the curvature 0.
    pub fn curvature_profile(&self) -> Vec<(Interval, f64)> {
        let mut start = 0.0;
        self.reference
            .iter()
            .map(|seg| {
                let interval = Interval::new(start, start + seg.length);
                start += seg.length;
                (interval, seg.curvature)
            })
            .collect()
    }

    /// The `d` band of the path at `s`: the hull of the bands of the lanes that hold `s`.
    /// On the straight road the lanes are side by side, so the band is the full
    /// cross-section: `[0, n·w]` on [`STRAIGHT_FWD`], `[-n·w, 0]` on [`STRAIGHT_BWD`]. On a junction path the lanes follow each other in `s`, so
    /// the band is the band of one lane, `[-w/2, w/2]`. A value of `s` outside the path
    /// gives the band at its first or its last point. `None` only for a path with no lanes,
    /// which the compiler does not make.
    pub fn d_band(&self, s: f64) -> Option<Interval> {
        let (first, last) = (self.lanes.first()?, self.lanes.last()?);
        let s = s.max(first.s.lo).min(last.s.hi);
        self.lanes
            .iter()
            .filter(|pl| pl.s.lo <= s && s <= pl.s.hi)
            .map(|pl| pl.d)
            .reduce(|a, b| a.hull(b))
    }
}

/// A conflict zone on one path: an `s` interval and the lanes of the path in it.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Zone {
    pub name: String,
    pub s: Interval,
    pub lanes: Vec<LaneId>,
}

/// How two paths meet. The `_a` fields are on the first path, the `_b` fields on the second.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum PairRelation {
    /// One shared `s` frame: `s_b = s_a + offset`.
    Parallel { offset: f64 },
    /// The paths share their lanes from `point_a` on `a` and `point_b` on `b` to the end.
    /// The bands can overlap before that point. This relation does not show that.
    Merge { point_a: f64, point_b: f64 },
    /// The paths share their lanes from the start to `point_a` on `a` and `point_b` on `b`.
    /// The bands can overlap after that point. This relation does not show that. It has no
    /// pair frame yet (D23 b): a pair atom on it is an error.
    Split { point_a: f64, point_b: f64 },
    /// No shared frame. The lane bands overlap in one zone on each path. If they overlap
    /// more than once, each zone is the hull of the overlaps.
    Crossing { zone_a: Zone, zone_b: Zone },
    /// The two paths of one straight road, in opposite directions on one reference line:
    /// `s_b = length - s_a` and `d_b = -d_a`. Thus `s_dot_b = -s_dot_a`. The two reference
    /// lines are on `y = 0`, so the map of `d` has no offset.
    Opposing { length: f64 },
    /// The lane bands do not overlap.
    None,
}

impl PairRelation {
    /// True if the two paths have a shared `s` frame at one or more points: `Parallel`,
    /// `Merge` and `Opposing`. A pair atom needs this relation.
    pub fn has_shared_frame(&self) -> bool {
        matches!(
            self,
            PairRelation::Parallel { .. }
                | PairRelation::Merge { .. }
                | PairRelation::Opposing { .. }
        )
    }

    /// The name of the relation, for an error message.
    pub fn kind(&self) -> &'static str {
        match self {
            PairRelation::Parallel { .. } => "Parallel",
            PairRelation::Merge { .. } => "Merge",
            PairRelation::Split { .. } => "Split",
            PairRelation::Crossing { .. } => "Crossing",
            PairRelation::Opposing { .. } => "Opposing",
            PairRelation::None => "None",
        }
    }

    /// True if the two paths have a shared `s` frame at `s_a` on the first path: always for
    /// `Parallel` and `Opposing`, and for `Merge` from `point_a`.
    #[expect(dead_code, reason = "stage 2 of the junction work uses this")]
    pub fn shares_frame_at(&self, s_a: f64) -> bool {
        match self {
            PairRelation::Parallel { .. } | PairRelation::Opposing { .. } => true,
            PairRelation::Merge { point_a, .. } => s_a >= *point_a,
            PairRelation::Split { .. } | PairRelation::Crossing { .. } | PairRelation::None => {
                false
            }
        }
    }

    /// The same relation, seen from the second path.
    fn swapped(&self) -> PairRelation {
        match self {
            PairRelation::Parallel { offset } => PairRelation::Parallel { offset: -offset },
            PairRelation::Merge { point_a, point_b } => PairRelation::Merge {
                point_a: *point_b,
                point_b: *point_a,
            },
            PairRelation::Split { point_a, point_b } => PairRelation::Split {
                point_a: *point_b,
                point_b: *point_a,
            },
            PairRelation::Crossing { zone_a, zone_b } => PairRelation::Crossing {
                zone_a: zone_b.clone(),
                zone_b: zone_a.clone(),
            },
            PairRelation::Opposing { length } => PairRelation::Opposing { length: *length },
            PairRelation::None => PairRelation::None,
        }
    }
}

/// The output of [`compile`]: lanes, paths and the relation of each pair of paths.
#[derive(Debug, Clone)]
pub(crate) struct LaneGraph {
    lanes: BTreeMap<LaneId, Lane>,
    paths: BTreeMap<PathId, Path>,
    relations: BTreeMap<(PathId, PathId), PairRelation>,
}

impl LaneGraph {
    pub fn lane(&self, id: &str) -> Option<&Lane> {
        self.lanes.get(id)
    }

    pub fn path(&self, id: &str) -> Option<&Path> {
        self.paths.get(id)
    }

    pub fn paths(&self) -> impl Iterator<Item = &Path> {
        self.paths.values()
    }

    /// The relation of `path_a` to `path_b`. `None` if a path id is unknown.
    pub fn relation(&self, path_a: &str, path_b: &str) -> Option<&PairRelation> {
        self.relations
            .get(&(path_a.to_string(), path_b.to_string()))
    }

    /// The number of lanes on `path`. 0 if the path id is unknown.
    pub fn lane_count(&self, path: &str) -> usize {
        self.path(path).map_or(0, |p| p.lanes.len())
    }

    /// The width of lane `index` on `path`, in metres. The lane centre is `d = index * w + w / 2`
    /// on a road with lanes of one width. If `index` is past the last lane, this is the width
    /// of the first lane, so that the caller can extend the road in `d`.
    pub fn band_width(&self, path: &str, index: usize) -> f64 {
        self.path(path)
            .and_then(|p| p.lanes.get(index).or_else(|| p.lanes.first()))
            .and_then(|pl| self.lane(&pl.lane))
            .map_or(0.0, |lane| lane.width)
    }

    /// The `d` of the centre of lane `index` on `path`: `index * w + w / 2` on a path with its
    /// lanes to the left of the reference line, as [`STRAIGHT_FWD`], and the negative of that
    /// on a path with its lanes to the right, as [`STRAIGHT_BWD`]. If `index` is past the
    /// last lane, the lane has the width of the first lane, as in [`LaneGraph::band_width`].
    pub fn lane_centre(&self, path: &str, index: usize) -> f64 {
        let w = self.band_width(path, index);
        let centre = index as f64 * w + w / 2.0;
        // The first band of a path with its lanes to the right ends at `d = 0`.
        let right = self
            .path(path)
            .and_then(|p| p.lanes.first())
            .is_some_and(|pl| pl.d.hi <= 0.0);
        if right {
            -centre
        } else {
            centre
        }
    }

    /// The width of the cross-section of `path`: the `d` distance from its first lane band
    /// to its last. For lanes of one width this is `w * lane count`.
    pub fn cross_section_width(&self, path: &str) -> f64 {
        let Some(p) = self.path(path) else {
            return 0.0;
        };
        let first = self.band_width(path, 0);
        if p.lanes
            .iter()
            .all(|pl| (pl.d.hi - pl.d.lo - first).abs() < UNIFORM_TOL)
        {
            first * p.lanes.len() as f64
        } else {
            p.lanes.iter().map(|pl| pl.d.hi - pl.d.lo).sum()
        }
    }

    /// The overlap of the lane bands of a `Merge` pair before the merge point, as one zone on
    /// each path: the zone on `a` and the zone on `b` (FINDINGS F-SWP33-1). The bands of each
    /// path stop at its merge point, thus each zone ends at the merge point or before it. An
    /// end closer than `CUT_TOL` to the merge point is the merge point.
    /// The names are `a~b` and `b~a`, as for a `Crossing` zone. `None` if the relation is not
    /// `Merge` or the bands do not overlap before the point.
    pub fn pre_merge_zones(&self, a: &str, b: &str) -> Option<(Zone, Zone)> {
        let Some(PairRelation::Merge { point_a, point_b }) = self.relation(a, b) else {
            return None;
        };
        let before = |id: &str, point: f64| -> Option<Path> {
            let path = self.path(id)?;
            let lanes = path
                .lanes
                .iter()
                .filter(|pl| pl.s.lo < point - CUT_TOL)
                .map(|pl| PathLane {
                    s: Interval::new(pl.s.lo, pl.s.hi.min(point)),
                    ..pl.clone()
                })
                .collect();
            Some(Path {
                id: path.id.clone(),
                reference: path.reference.clone(),
                lanes,
            })
        };
        let (path_a, path_b) = (before(a, *point_a)?, before(b, *point_b)?);
        let (za, zb) = zones::overlap(&zones::cells(&path_a), &zones::cells(&path_b))?;
        // The overlap ends at the merge point up to the rounding of the geometry. The zone
        // must end at the point exactly, where the merge frame starts (`s >= point`).
        let to_point = |z: Interval, point: f64| {
            let hi = if point - z.hi < CUT_TOL { point } else { z.hi };
            Interval::new(z.lo, hi)
        };
        Some((
            zone(a, b, to_point(za, *point_a)),
            zone(b, a, to_point(zb, *point_b)),
        ))
    }

    /// The conflict zone on `a` and on `b`: the zones of a `Crossing` pair, or the
    /// [`LaneGraph::pre_merge_zones`] of a `Merge` pair. `None` for each other relation.
    pub fn conflict_zones(&self, a: &str, b: &str) -> Option<(Zone, Zone)> {
        match self.relation(a, b)? {
            PairRelation::Crossing { zone_a, zone_b } => Some((zone_a.clone(), zone_b.clone())),
            PairRelation::Merge { .. } => self.pre_merge_zones(a, b),
            PairRelation::Parallel { .. }
            | PairRelation::Split { .. }
            | PairRelation::Opposing { .. }
            | PairRelation::None => None,
        }
    }
}

/// The lane graph of the road of a scenario spec.
///
/// - A straight road compiles to two paths, [`STRAIGHT_FWD`] and [`STRAIGHT_BWD`]. A spec with no road gets two
///   forward lanes of 3.5 m. A road with no length gets
///   `duration * rules.road_length_per_second`, as the parser does. The solver reads lanes in
///   `d`, thus the length does not change any value.
/// - A `t_junction` road compiles [`RoadNetwork::t_junction`] with its three values.
///
/// # Errors
/// The [`RoadError`] of the compiler.
pub(crate) fn lane_graph(spec: &ScenarioSpec) -> Result<LaneGraph, RoadError> {
    let network = match &spec.road {
        Some(RoadSpec::TJunction(junction)) => {
            RoadNetwork::t_junction(junction.lane_width, junction.corner, junction.arm_length)
        }
        Some(RoadSpec::Straight(road)) => straight_network(spec, road.clone()),
        None => straight_network(
            spec,
            StraightRoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, 1],
                road_length: None,
            },
        ),
    };
    compile(&network)
}

/// The straight road `road` of `spec`, with a length.
fn straight_network(spec: &ScenarioSpec, mut road: StraightRoadSpec) -> RoadNetwork {
    road.road_length
        .get_or_insert(spec.duration * spec.rules.road_length_per_second);
    RoadNetwork::Straight(road)
}

/// The lane graph of a spec with a straight road or no road, for tests.
#[cfg(test)]
pub(crate) fn straight_graph(spec: &ScenarioSpec) -> LaneGraph {
    assert!(
        !matches!(spec.road, Some(RoadSpec::TJunction(_))),
        "straight_graph needs a straight road"
    );
    lane_graph(spec).expect("a straight road with a length compiles")
}

/// A road error is a validation error of the spec, with the text of the [`RoadError`].
impl From<RoadError> for crate::error::ScenarioGenError {
    fn from(e: RoadError) -> Self {
        crate::error::ScenarioGenError::InvalidSpec(format!("road: {e}"))
    }
}

/// Why a road network does not compile.
#[derive(Debug, Clone, PartialEq, Error)]
pub(crate) enum RoadError {
    #[error("the straight road has no road_length")]
    MissingRoadLength,
    #[error("the name `{0}` is used for more than one lane or more than one path")]
    Duplicate(String),
    #[error("`{referrer}` refers to the unknown lane `{lane}`")]
    UnknownLane { referrer: String, lane: LaneId },
    #[error("lane `{from}` ends {distance} m from the start of its successor `{to}`")]
    Gap {
        from: LaneId,
        to: LaneId,
        distance: f64,
    },
    #[error("lane `{0}` has no centreline")]
    EmptyLane(LaneId),
    #[error("path `{0}` has no lanes")]
    EmptyPath(PathId),
    #[error("path `{path}` is not connected: `{to}` is not a successor of `{from}`")]
    NotConnected {
        path: PathId,
        from: LaneId,
        to: LaneId,
    },
    #[error(
        "paths `{a}` and `{b}` share a lane, but not from their starts or up to their ends \
         (only a split or a merge is supported)"
    )]
    SharedLaneInTheMiddle { a: PathId, b: PathId },
}

/// Compile a road network into a lane graph.
///
/// # Errors
/// A [`RoadError`] for a gap between two connected lanes, an unknown lane name, a path that
/// is not connected, and the other cases of that enum.
pub(crate) fn compile(network: &RoadNetwork) -> Result<LaneGraph, RoadError> {
    match network {
        RoadNetwork::Straight(spec) => compile_straight(spec),
        RoadNetwork::Lanes(lanes) => compile_lanes(lanes),
    }
}

/// Two paths on `y = 0`, each with all lanes. On [`STRAIGHT_FWD`], in the `+x` direction, lane
/// `i` is the band `d ∈ [i·w, (i+1)·w]` with its centre at `d = i·w + w/2`. On
/// [`STRAIGHT_BWD`], in the `-x` direction from `x = L`, lane `i` is the band
/// `d ∈ [-(i+1)·w, -i·w]`. The two paths are `Opposing { length: L }`.
fn compile_straight(spec: &StraightRoadSpec) -> Result<LaneGraph, RoadError> {
    let length = spec.road_length.ok_or(RoadError::MissingRoadLength)?;
    let w = spec.lane_width;
    let n = spec.num_lanes;
    let mut lanes = BTreeMap::new();
    let mut bands = Vec::new();
    let mut bands_bwd = Vec::new();
    for i in 0..n {
        let id = i.to_string();
        let lo = i as f64 * w;
        let lane = Lane {
            id: id.clone(),
            centreline: vec![Segment::line(0.0, lo + w / 2.0, 0.0, length)],
            width: w,
            direction: if spec.get_lane_direction(i) == 1 {
                Direction::Forward
            } else {
                Direction::Backward
            },
            left: (i + 1 < n).then(|| (i + 1).to_string()),
            right: (i > 0).then(|| (i - 1).to_string()),
            successors: Vec::new(),
        };
        lanes.insert(id.clone(), lane);
        bands_bwd.push(PathLane {
            lane: id.clone(),
            s: Interval::new(0.0, length),
            d: Interval::new(-(lo + w), -lo),
        });
        bands.push(PathLane {
            lane: id,
            s: Interval::new(0.0, length),
            d: Interval::new(lo, lo + w),
        });
    }
    let fwd = Path {
        id: STRAIGHT_FWD.to_string(),
        reference: vec![Segment::line(0.0, 0.0, 0.0, length)],
        lanes: bands,
    };
    let bwd = Path {
        id: STRAIGHT_BWD.to_string(),
        reference: vec![Segment::line(length, 0.0, std::f64::consts::PI, length)],
        lanes: bands_bwd,
    };
    let (f, b) = (fwd.id.clone(), bwd.id.clone());
    let relations = BTreeMap::from([
        (
            (f.clone(), f.clone()),
            PairRelation::Parallel { offset: 0.0 },
        ),
        (
            (b.clone(), b.clone()),
            PairRelation::Parallel { offset: 0.0 },
        ),
        ((f.clone(), b.clone()), PairRelation::Opposing { length }),
        ((b.clone(), f.clone()), PairRelation::Opposing { length }),
    ]);
    Ok(LaneGraph {
        lanes,
        paths: BTreeMap::from([(f, fwd), (b, bwd)]),
        relations,
    })
}

fn compile_lanes(network: &LaneNetwork) -> Result<LaneGraph, RoadError> {
    let defs = check_lanes(network)?;
    let mut paths = Vec::new();
    for def in &network.paths {
        paths.push(build_path(def, &defs)?);
    }
    let mut seen = BTreeSet::new();
    for path in &paths {
        if !seen.insert(path.id.clone()) {
            return Err(RoadError::Duplicate(path.id.clone()));
        }
    }

    // The relation of each pair, on the lanes before the cut at the zones.
    let cells: Vec<_> = paths.iter().map(zones::cells).collect();
    let mut relations = BTreeMap::new();
    for (i, a) in paths.iter().enumerate() {
        relations.insert(
            (a.id.clone(), a.id.clone()),
            PairRelation::Parallel { offset: 0.0 },
        );
        for (j, b) in paths.iter().enumerate().skip(i + 1) {
            let relation = match shared_lanes(&network.paths[i], &network.paths[j], a, b)? {
                Some(relation) => relation,
                None => match zones::overlap(&cells[i], &cells[j]) {
                    Some((za, zb)) => PairRelation::Crossing {
                        zone_a: zone(&a.id, &b.id, za),
                        zone_b: zone(&b.id, &a.id, zb),
                    },
                    None => PairRelation::None,
                },
            };
            relations.insert((b.id.clone(), a.id.clone()), relation.swapped());
            relations.insert((a.id.clone(), b.id.clone()), relation);
        }
    }

    let (lanes, pieces) = cut_at_zones(&defs, &paths, &relations);
    for path in &mut paths {
        path.lanes = path_lanes(
            path.lanes
                .iter()
                .flat_map(|pl| pieces[&pl.lane].iter().cloned()),
            &lanes,
        );
    }
    for ((a, b), relation) in &mut relations {
        if let PairRelation::Crossing { zone_a, zone_b } = relation {
            for (zone, id) in [(zone_a, a), (zone_b, b)] {
                let Some(path) = paths.iter().find(|p| &p.id == id) else {
                    continue;
                };
                zone.lanes = path
                    .lanes
                    .iter()
                    .filter(|pl| pl.s.lo >= zone.s.lo - CUT_TOL && pl.s.hi <= zone.s.hi + CUT_TOL)
                    .map(|pl| pl.lane.clone())
                    .collect();
            }
        }
    }

    Ok(LaneGraph {
        lanes,
        paths: paths.into_iter().map(|p| (p.id.clone(), p)).collect(),
        relations,
    })
}

/// The zone on `path` against `other`. The compiler fills in the lanes after the cut.
fn zone(path: &str, other: &str, s: Interval) -> Zone {
    Zone {
        name: format!("{path}~{other}"),
        s,
        lanes: Vec::new(),
    }
}

/// The lanes by id, after the checks of names, duplicates and gaps.
fn check_lanes(network: &LaneNetwork) -> Result<BTreeMap<LaneId, &LaneDef>, RoadError> {
    let mut defs = BTreeMap::new();
    for def in &network.lanes {
        if def.centreline.is_empty() {
            return Err(RoadError::EmptyLane(def.id.clone()));
        }
        if defs.insert(def.id.clone(), def).is_some() {
            return Err(RoadError::Duplicate(def.id.clone()));
        }
    }
    for def in &network.lanes {
        let named = def
            .left
            .iter()
            .chain(def.right.iter())
            .chain(def.successors.iter());
        for name in named {
            if !defs.contains_key(name) {
                return Err(RoadError::UnknownLane {
                    referrer: def.id.clone(),
                    lane: name.clone(),
                });
            }
        }
    }
    for def in &network.lanes {
        for next in &def.successors {
            let (Some(last), Some(first)) = (def.centreline.last(), defs[next].centreline.first())
            else {
                continue; // Not possible: the first loop rejects an empty centreline.
            };
            let (end, start) = (last.end(), first.start);
            let distance = (start.x - end.x).hypot(start.y - end.y);
            if distance > GAP_TOL {
                return Err(RoadError::Gap {
                    from: def.id.clone(),
                    to: next.clone(),
                    distance,
                });
            }
        }
    }
    Ok(defs)
}

/// The path of `def`: the centrelines of its lanes in series, each lane a band
/// `d ∈ [-width/2, width/2]`.
fn build_path(def: &PathDef, defs: &BTreeMap<LaneId, &LaneDef>) -> Result<Path, RoadError> {
    if def.lanes.is_empty() {
        return Err(RoadError::EmptyPath(def.id.clone()));
    }
    for name in &def.lanes {
        if !defs.contains_key(name) {
            return Err(RoadError::UnknownLane {
                referrer: def.id.clone(),
                lane: name.clone(),
            });
        }
    }
    for pair in def.lanes.windows(2) {
        if !defs[&pair[0]].successors.contains(&pair[1]) {
            return Err(RoadError::NotConnected {
                path: def.id.clone(),
                from: pair[0].clone(),
                to: pair[1].clone(),
            });
        }
    }
    let lanes: Vec<_> = def.lanes.iter().map(|name| defs[name]).collect();
    Ok(Path {
        id: def.id.clone(),
        reference: lanes
            .iter()
            .flat_map(|l| l.centreline.iter().copied())
            .collect(),
        lanes: lanes
            .iter()
            .scan(0.0, |s, l| {
                let length: f64 = l.centreline.iter().map(|seg| seg.length).sum();
                let band = PathLane {
                    lane: l.id.clone(),
                    s: Interval::new(*s, *s + length),
                    d: Interval::new(-l.width / 2.0, l.width / 2.0),
                };
                *s += length;
                Some(band)
            })
            .collect(),
    })
}

/// `Some(Merge)` if the two paths share their lanes from some point to the end, `Some(Split)`
/// if they share their lanes from the start to some point, `None` if they share no lane.
/// Two equal paths are a `Merge` at `s = 0`.
fn shared_lanes(
    def_a: &PathDef,
    def_b: &PathDef,
    a: &Path,
    b: &Path,
) -> Result<Option<PairRelation>, RoadError> {
    let in_b: BTreeSet<&LaneId> = def_b.lanes.iter().collect();
    let shared = def_a.lanes.iter().filter(|l| in_b.contains(l)).count();
    if shared == 0 {
        return Ok(None);
    }
    let tail = def_a
        .lanes
        .iter()
        .rev()
        .zip(def_b.lanes.iter().rev())
        .take_while(|(x, y)| x == y)
        .count();
    if tail == shared {
        let point = |p: &Path| p.lanes[p.lanes.len() - tail].s.lo;
        return Ok(Some(PairRelation::Merge {
            point_a: point(a),
            point_b: point(b),
        }));
    }
    let head = def_a
        .lanes
        .iter()
        .zip(def_b.lanes.iter())
        .take_while(|(x, y)| x == y)
        .count();
    if head == shared {
        let point = |p: &Path| p.lanes[head - 1].s.hi;
        return Ok(Some(PairRelation::Split {
            point_a: point(a),
            point_b: point(b),
        }));
    }
    Err(RoadError::SharedLaneInTheMiddle {
        a: a.id.clone(),
        b: b.id.clone(),
    })
}

/// Cut each lane at the ends of each zone on it. A cut lane `l` becomes `l.0`, `l.1`, …
/// The neighbours of a cut lane, and the links to a neighbour that is cut, are removed.
/// Returns the lanes and, for each original lane, its pieces in order.
fn cut_at_zones(
    defs: &BTreeMap<LaneId, &LaneDef>,
    paths: &[Path],
    relations: &BTreeMap<(PathId, PathId), PairRelation>,
) -> (BTreeMap<LaneId, Lane>, BTreeMap<LaneId, Vec<LaneId>>) {
    let mut cuts: BTreeMap<&str, Vec<f64>> = BTreeMap::new();
    for ((a, _), relation) in relations {
        let PairRelation::Crossing { zone_a, .. } = relation else {
            continue;
        };
        let Some(path) = paths.iter().find(|p| &p.id == a) else {
            continue;
        };
        for end in [zone_a.s.lo, zone_a.s.hi] {
            for pl in &path.lanes {
                if end > pl.s.lo + CUT_TOL && end < pl.s.hi - CUT_TOL {
                    cuts.entry(&pl.lane).or_default().push(end - pl.s.lo);
                }
            }
        }
    }

    let mut pieces: BTreeMap<LaneId, Vec<LaneId>> = BTreeMap::new();
    let mut lanes = BTreeMap::new();
    for (id, def) in defs {
        let Some(at) = cuts.get_mut(id.as_str()) else {
            pieces.insert(id.clone(), vec![id.clone()]);
            continue;
        };
        at.sort_by(f64::total_cmp);
        at.dedup_by(|x, y| (*x - *y).abs() < CUT_TOL);
        let length: f64 = def.centreline.iter().map(|seg| seg.length).sum();
        let bounds: Vec<f64> = std::iter::once(0.0)
            .chain(at.iter().copied())
            .chain(std::iter::once(length))
            .collect();
        let ids: Vec<LaneId> = (0..bounds.len() - 1).map(|k| format!("{id}.{k}")).collect();
        for (k, piece) in ids.iter().enumerate() {
            lanes.insert(
                piece.clone(),
                Lane {
                    id: piece.clone(),
                    centreline: sub_line(&def.centreline, bounds[k], bounds[k + 1]),
                    width: def.width,
                    direction: Direction::Forward,
                    left: None,
                    right: None,
                    successors: match ids.get(k + 1) {
                        Some(next) => vec![next.clone()],
                        None => def.successors.clone(),
                    },
                },
            );
        }
        pieces.insert(id.clone(), ids);
    }
    for (id, def) in defs {
        if pieces[id].len() > 1 {
            continue;
        }
        let uncut = |n: &Option<LaneId>| n.clone().filter(|n| pieces[n].len() == 1);
        lanes.insert(
            id.clone(),
            Lane {
                id: id.clone(),
                centreline: def.centreline.clone(),
                width: def.width,
                direction: Direction::Forward,
                left: uncut(&def.left),
                right: uncut(&def.right),
                successors: def.successors.clone(),
            },
        );
    }
    // A successor that is cut becomes its first piece. The links between the pieces of one
    // lane already name pieces.
    for lane in lanes.values_mut() {
        for next in &mut lane.successors {
            if let Some(first) = pieces.get(next.as_str()) {
                *next = first[0].clone();
            }
        }
    }
    (lanes, pieces)
}

/// The part of a centreline from `from` to `to`.
fn sub_line(centreline: &[Segment], from: f64, to: f64) -> Vec<Segment> {
    let mut out = Vec::new();
    let mut start = 0.0;
    for seg in centreline {
        let end = start + seg.length;
        let (lo, hi) = (from.max(start), to.min(end));
        if hi > lo {
            out.push(seg.sub(lo - start, hi - start));
        }
        start = end;
    }
    out
}

/// The bands of the lanes `ids` in series.
fn path_lanes(ids: impl Iterator<Item = LaneId>, lanes: &BTreeMap<LaneId, Lane>) -> Vec<PathLane> {
    let mut s = 0.0;
    ids.map(|id| {
        let lane = &lanes[&id];
        let length: f64 = lane.centreline.iter().map(|seg| seg.length).sum();
        let band = PathLane {
            lane: id,
            s: Interval::new(s, s + length),
            d: Interval::new(-lane.width / 2.0, lane.width / 2.0),
        };
        s += length;
        band
    })
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    const TOL: f64 = 1e-9;

    fn close(actual: f64, expected: f64, what: &str) {
        assert!(
            (actual - expected).abs() <= TOL,
            "{what}: got {actual}, expected {expected}"
        );
    }

    /// The straight road compiles to two paths on `y = 0`: `road_fwd` in the `+x` direction and
    /// `road_bwd` in the `-x` direction from `x = L`. Each path holds every lane, with the lane
    /// ids `"0"` to `"n-1"`. On `road_fwd`, `s = x` and `d = y`, and lane `i` is the band
    /// `[i·w, (i+1)·w]` with its centre at `i·w + w/2`, the centre that
    /// `encode_lane_position_coupling_at_time` (`src/solver/encoders/cartesian.rs`) gives. On
    /// `road_bwd`, `s = L - x` and `d = -y`, and lane `i` is the band `[-(i+1)·w, -i·w]`. Each
    /// path is `Parallel { offset: 0 }` with itself, and the two paths are
    /// `Opposing { length: L }` in the two orders.
    #[test]
    fn straight_road_compiles_to_two_paths_with_a_band_for_each_lane() {
        let (w, length) = (3.5, 200.0);
        let spec = StraightRoadSpec {
            num_lanes: 4,
            lane_width: w,
            lane_directions: vec![1, 1, -1, -1],
            road_length: Some(length),
        };
        let graph = compile(&RoadNetwork::Straight(spec)).expect("the straight road compiles");

        assert_eq!(
            graph.paths().map(|p| p.id.as_str()).collect::<Vec<_>>(),
            vec![STRAIGHT_BWD, STRAIGHT_FWD]
        );
        let directions = [
            Direction::Forward,
            Direction::Forward,
            Direction::Backward,
            Direction::Backward,
        ];
        // (path, sign of `d` of the lanes): `x = s, y = d` on `road_fwd`, `x = L - s, y = -d`
        // on `road_bwd`.
        for (id, sign) in [(STRAIGHT_FWD, 1.0), (STRAIGHT_BWD, -1.0)] {
            let path = graph.path(id).expect("the path exists");
            close(path.length(), length, &format!("{id}: length"));
            assert_eq!(path.lanes.len(), 4, "{id}: lanes");
            for (i, band) in path.lanes.iter().enumerate() {
                let what = |q: &str| format!("{id}, lane {i}: {q}");
                assert_eq!(band.lane, i.to_string(), "{}", what("lane id"));
                let edge = i as f64 * w;
                let (lo, hi) = if sign > 0.0 {
                    (edge, edge + w)
                } else {
                    (-edge - w, -edge)
                };
                assert_eq!((band.d.lo, band.d.hi), (lo, hi), "{}", what("band"));
                assert_eq!((band.s.lo, band.s.hi), (0.0, length), "{}", what("s"));
                let centre = sign * (edge + w / 2.0);
                close(graph.lane_centre(id, i), centre, &what("lane_centre"));
                close(graph.band_width(id, i), w, &what("band_width"));
                // The world point of the lane centre at `s = 120`.
                let p = path.to_world(120.0, centre);
                let x = if sign > 0.0 { 120.0 } else { length - 120.0 };
                close(p.x, x, &what("x of the lane centre"));
                close(p.y, edge + w / 2.0, &what("y of the lane centre"));
                let lane = graph.lane(&band.lane).expect("the band names a lane");
                close(
                    lane.centreline[0].point_at(0.0).y,
                    edge + w / 2.0,
                    &what("centreline y"),
                );
                assert_eq!(lane.direction, directions[i], "{}", what("direction"));
            }
            close(
                graph.cross_section_width(id),
                4.0 * w,
                &format!("{id}: width"),
            );
            // The lanes are side by side: the `d` band at each `s`, also past the ends, is the
            // full cross-section. The reference line is one line, so it has no curved segment.
            let full = if sign > 0.0 {
                Interval::new(0.0, 4.0 * w)
            } else {
                Interval::new(-4.0 * w, 0.0)
            };
            for s in [-5.0, 0.0, 120.0, length, length + 5.0] {
                assert_eq!(path.d_band(s), Some(full), "{id}: d band at s = {s}");
            }
            assert_eq!(
                path.curvature_profile(),
                vec![(Interval::new(0.0, length), 0.0)],
                "{id}: curvature"
            );
            assert_eq!(
                graph.relation(id, id),
                Some(&PairRelation::Parallel { offset: 0.0 }),
                "{id} with itself"
            );
        }
        close(
            graph
                .path(STRAIGHT_BWD)
                .expect("road_bwd")
                .to_world(0.0, 0.0)
                .heading,
            PI,
            "heading of road_bwd",
        );
        for (a, b) in [(STRAIGHT_FWD, STRAIGHT_BWD), (STRAIGHT_BWD, STRAIGHT_FWD)] {
            assert_eq!(
                graph.relation(a, b),
                Some(&PairRelation::Opposing { length }),
                "{a} to {b}"
            );
        }
    }

    /// The T-junction of `RoadNetwork::t_junction` with `w = 3.5`, `corner c = 2`, arms of
    /// `L = 50`. The left turn is a quarter arc of radius `R = 1.5·w + c = 7.25` with its
    /// centre at `C = (-w - c, w + c)`, from `(-w - c, -w/2)` with heading 0.
    #[test]
    fn t_junction_left_turn_crosses_the_south_bound_path_in_closed_form_zones() {
        let (w, c, arm) = (3.5, 2.0, 50.0);
        let r = 1.5 * w + c;
        let graph = compile(&RoadNetwork::t_junction(w, c, arm)).expect("the T-junction compiles");

        // The left-turn path: the stem arm, the arc, the north arm.
        let left = graph.path("left_turn").expect("left-turn path");
        close(left.length(), arm + r * FRAC_PI_2 + arm, "left-turn length");

        // The arc ends at `C + (R, 0) = (w/2, w + c)` with heading +90°.
        let end = left.to_world(arm + r * FRAC_PI_2, 0.0);
        close(end.x, w / 2.0, "x at the end of the arc");
        close(end.y, w + c, "y at the end of the arc");
        close(end.heading, FRAC_PI_2, "heading at the end of the arc");
        // Half-way along the arc: `C + R·(sin 45°, -cos 45°)`, heading +45°.
        let half = left.to_world(arm + r * PI / 4.0, 0.0);
        close(half.x, -w - c + r * (PI / 4.0).sin(), "x half-way");
        close(half.y, w + c - r * (PI / 4.0).cos(), "y half-way");
        close(half.heading, PI / 4.0, "heading half-way");

        // The reference line is the lane centre: the stem line, the arc of curvature `1/R`
        // (left, thus positive), the north line. The lanes follow each other in `s`, so the
        // `d` band at each `s` is the band of one lane.
        let profile = left.curvature_profile();
        let expected = [
            (0.0, arm, 0.0),
            (arm, arm + r * FRAC_PI_2, 1.0 / r),
            (arm + r * FRAC_PI_2, 2.0 * arm + r * FRAC_PI_2, 0.0),
        ];
        assert_eq!(profile.len(), expected.len(), "segments of {profile:?}");
        for ((interval, k), (lo, hi, curvature)) in profile.iter().zip(expected) {
            close(interval.lo, lo, "segment start");
            close(interval.hi, hi, "segment end");
            close(*k, curvature, "segment curvature");
        }
        for s in [-1.0, 0.0, arm, arm + r * PI / 4.0, left.length() + 1.0] {
            assert_eq!(
                left.d_band(s),
                Some(Interval::new(-w / 2.0, w / 2.0)),
                "d band at s = {s}"
            );
        }

        // Zone on the left turn. The cross-section at the arc angle `φ ∈ [-90°, 0°]` is
        // the radial segment `r ∈ [R - w/2, R + w/2] = [w + c, 2w + c]` from `C`, with
        // `x = -w - c + r·cos φ`. The south-bound band is `x ∈ (-w, 0)`. The segment meets it
        // if its outer end has `x > -w`, i.e. `cos φ > c / (2w + c)`, and its inner end has
        // `x < 0`, i.e. `φ ≠ 0`. With `s = arm + R·(φ + 90°)`, the zone is
        // `[arm + R·asin(c / (2w + c)), arm + R·π/2]`.
        //
        // Zone on the south-bound path. Its cross-section at `y` is `x ∈ [-w, 0]`, so the
        // distance to `C` runs from `sqrt(c² + Δy²)` to `sqrt((w + c)² + Δy²)`, with
        // `Δy = y - (w + c)`. It meets the open band `(w + c, 2w + c)` of the arc if
        // `Δy ≠ 0` and `c² + Δy² < (2w + c)²`, i.e. `0 < -Δy < 2·sqrt(w·(w + c))`. The path
        // starts at `y = w + c + arm` and runs south, thus `s = arm - Δy`, and the zone is
        // `[arm, arm + 2·sqrt(w·(w + c))]`.
        let relation = graph
            .relation("left_turn", "straight_sb")
            .expect("both paths exist");
        let PairRelation::Crossing { zone_a, zone_b } = relation else {
            panic!("left turn and straight south-bound: expected Crossing, got {relation:?}");
        };
        close(
            zone_a.s.lo,
            arm + r * (c / (2.0 * w + c)).asin(),
            "zone_a start",
        );
        close(zone_a.s.hi, arm + r * FRAC_PI_2, "zone_a end");
        close(zone_b.s.lo, arm, "zone_b start");
        close(zone_b.s.hi, arm + 2.0 * (w * (w + c)).sqrt(), "zone_b end");

        // The compiler cuts each lane at the ends of each zone on it. The zone of
        // `south_left` (see `t_junction_relation_of_each_pair_of_the_six_paths`) cuts
        // `left_turn` again at `arm + R·asin((2w + c) / (2(w + c)))`, inside this zone, and
        // cuts `sb_through` again at `arm + 2(w + c) - 2·sqrt(w·(w + c))`, inside this zone.
        // Thus each zone holds two pieces, and their lengths add up to the zone.
        for (zone, pieces) in [
            (zone_a, ["left_turn.1", "left_turn.2"]),
            (zone_b, ["sb_through.0", "sb_through.1"]),
        ] {
            assert_eq!(
                zone.lanes,
                pieces.map(String::from),
                "lanes of {}",
                zone.name
            );
            let length: f64 = pieces
                .iter()
                .flat_map(|id| &graph.lane(id).expect("zone lane").centreline)
                .map(|seg| seg.length)
                .sum();
            close(
                length,
                zone.s.hi - zone.s.lo,
                &format!("length of {}", zone.name),
            );
        }
        assert_eq!(
            graph.lane("left_turn.0").map(|l| l.successors.clone()),
            Some(vec!["left_turn.1".to_string()])
        );

        // The seen-from-the-other-side relation swaps the zones.
        assert_eq!(
            graph.relation("straight_sb", "left_turn"),
            Some(&PairRelation::Crossing {
                zone_a: zone_b.clone(),
                zone_b: zone_a.clone(),
            })
        );
        // The left turn merges into the north arm after the arc; the straight north-bound
        // path reaches it after `arm + 2·(w + c)`.
        let Some(PairRelation::Merge { point_a, point_b }) =
            graph.relation("left_turn", "straight_nb")
        else {
            panic!("left turn and straight north-bound: expected Merge");
        };
        close(
            *point_a,
            arm + r * FRAC_PI_2,
            "merge point on the left turn",
        );
        close(
            *point_b,
            arm + 2.0 * (w + c),
            "merge point on the north-bound path",
        );
        // The two straight paths are adjacent lanes: their bands touch at `x = 0` only.
        assert_eq!(
            graph.relation("straight_nb", "straight_sb"),
            Some(&PairRelation::None)
        );
    }

    /// The `t_junction` key of the YAML reaches the road compiler: the lane graph of the spec
    /// has the six paths of [`RoadNetwork::t_junction`] with the lengths of the YAML values,
    /// and the left turn crosses the straight south-bound path.
    #[test]
    fn t_junction_yaml_gives_the_lane_graph_of_the_preset() {
        let yaml = r#"
scenario_type: enter_lead
time_step: 0.5
duration: 10.0
road:
  t_junction:
    lane_width: 3.5
    corner: 2.0
    arm_length: 50.0
actors: []
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;
        let spec: ScenarioSpec = serde_saphyr::from_str(yaml).expect("the spec parses");
        let graph = lane_graph(&spec).expect("the T-junction compiles");

        let (w, c, arm) = (3.5, 2.0, 50.0);
        let (left, right) = ((1.5 * w + c) * FRAC_PI_2, (w / 2.0 + c) * FRAC_PI_2);
        // In the order of the ids.
        let lengths = [
            ("left_turn", arm + left + arm),
            ("north_right", arm + right + arm),
            ("right_turn", arm + right + arm),
            ("south_left", arm + left + arm),
            ("straight_nb", arm + 2.0 * (w + c) + arm),
            ("straight_sb", arm + 2.0 * (w + c) + arm),
        ];
        assert_eq!(
            graph.paths().map(|p| p.id.as_str()).collect::<Vec<_>>(),
            lengths.map(|(id, _)| id)
        );
        for (id, length) in lengths {
            close(graph.path(id).expect("path").length(), length, id);
        }
        let relation = graph.relation("left_turn", "straight_sb");
        assert!(
            matches!(relation, Some(PairRelation::Crossing { .. })),
            "left_turn and straight_sb: expected Crossing, got {relation:?}"
        );
    }

    /// The relation of each pair of the six paths of the T (D21 (a)), with `w = 3.5`,
    /// `c = 2`, arms of `L = 50`, `e = w + c`, left-turn radius `R = 1.5·w + c` and
    /// right-turn radius `r = w/2 + c`. Each expected value comes from the geometry:
    ///
    /// - `Split` and `Merge`: the paths share their first or their last lane. A split is at
    ///   the end of the shared arm, `s = L`. A merge is at the start of the shared arm, after
    ///   the connecting lane of each path: `L + R·π/2`, `L + r·π/2` or `L + 2e`.
    /// - `None`: the lane bands only touch. `right_turn` and `south_left` are arcs about
    ///   one centre `(-e, -e)`, with the radial bands `[c, e]` and `[e, e + w]`.
    ///   `north_right` and `left_turn` are such arcs about `(-e, e)`. `right_turn` and
    ///   `north_right` have `x ≤ 0`, thus they touch `straight_nb` (`x ∈ [0, w]`) only at
    ///   `x = 0`. `right_turn` has `y ≤ 0` and `north_right` has `y ≥ 0`.
    /// - `Crossing` of `left_turn` and `south_left`: the annuli `[e, e + w]` about
    ///   `(-e, e)` and `(-e, -e)`. At the arc angle `φ` of `left_turn` (from -90°), the
    ///   squared distance from `(-e, -e)` of the point at radius `ρ` is
    ///   `ρ² + 4e·ρ·sin φ + 4e²`. It is above `e²` at `ρ = e` for each `φ > -90°`, and its
    ///   minimum `4e²·cos² φ` is below `(e + w)²` while `cos φ < (e + w) / (2e)`. Thus the
    ///   zone on `left_turn` is `[L, L + R·asin((e + w) / (2e))]`. (The minimum is at
    ///   `ρ = sqrt(4e² - (e + w)²)`, in `[e, e + w]` because `c ≥ (√3 - 1)/2 · w`.) The
    ///   reflection `y → -y` with the direction reversed maps one path onto the other, thus
    ///   the zone on `south_left` is `[L + R·acos((e + w) / (2e)), L + R·π/2]`.
    /// - `Crossing` of `straight_sb` and `south_left`: the same reflection maps the pair
    ///   `left_turn` and `straight_sb` (closed form in
    ///   `t_junction_left_turn_crosses_the_south_bound_path_in_closed_form_zones`) onto it.
    ///   The zone on `south_left` is `[L, L + R·(π/2 - asin(c / (2w + c)))]`, the zone on
    ///   `straight_sb` is `[L + 2e - 2·sqrt(w·e), L + 2e]`.
    ///
    /// The pair `left_turn` and `straight_sb` is in the test above.
    #[test]
    fn t_junction_relation_of_each_pair_of_the_six_paths() {
        enum Kind {
            Split(f64, f64),
            Merge(f64, f64),
            Crossing((f64, f64), (f64, f64)),
            None,
        }
        let (w, c, arm) = (3.5, 2.0, 50.0);
        let e = w + c;
        let (big, small) = (1.5 * w + c, w / 2.0 + c);
        let (left, right, through) = (big * FRAC_PI_2, small * FRAC_PI_2, 2.0 * e);
        let k = (e + w) / (2.0 * e);
        let graph = compile(&RoadNetwork::t_junction(w, c, arm)).expect("the T-junction compiles");

        let rows = [
            (
                "left_turn",
                "straight_nb",
                Kind::Merge(arm + left, arm + through),
            ),
            ("left_turn", "right_turn", Kind::Split(arm, arm)),
            (
                "left_turn",
                "south_left",
                Kind::Crossing(
                    (arm, arm + big * k.asin()),
                    (arm + big * k.acos(), arm + left),
                ),
            ),
            ("left_turn", "north_right", Kind::None),
            ("straight_nb", "straight_sb", Kind::None),
            ("straight_nb", "right_turn", Kind::None),
            ("straight_nb", "south_left", Kind::Split(arm, arm)),
            ("straight_nb", "north_right", Kind::None),
            (
                "straight_sb",
                "right_turn",
                Kind::Merge(arm + through, arm + right),
            ),
            (
                "straight_sb",
                "south_left",
                Kind::Crossing(
                    (arm + through - 2.0 * (w * e).sqrt(), arm + through),
                    (arm, arm + big * (FRAC_PI_2 - (c / (2.0 * w + c)).asin())),
                ),
            ),
            ("straight_sb", "north_right", Kind::Split(arm, arm)),
            ("right_turn", "south_left", Kind::None),
            ("right_turn", "north_right", Kind::None),
            (
                "south_left",
                "north_right",
                Kind::Merge(arm + left, arm + right),
            ),
        ];
        for (a, b, kind) in rows {
            let relation = graph.relation(a, b).expect("both paths exist");
            let what = |q: &str| format!("{a} and {b}: {q}");
            match (kind, relation) {
                (Kind::Split(pa, pb), PairRelation::Split { point_a, point_b })
                | (Kind::Merge(pa, pb), PairRelation::Merge { point_a, point_b }) => {
                    close(*point_a, pa, &what("point_a"));
                    close(*point_b, pb, &what("point_b"));
                }
                (Kind::Crossing(za, zb), PairRelation::Crossing { zone_a, zone_b }) => {
                    close(zone_a.s.lo, za.0, &what("zone_a start"));
                    close(zone_a.s.hi, za.1, &what("zone_a end"));
                    close(zone_b.s.lo, zb.0, &what("zone_b start"));
                    close(zone_b.s.hi, zb.1, &what("zone_b end"));
                }
                (Kind::None, PairRelation::None) => {}
                (_, other) => panic!("{}", what(&format!("got {other:?}"))),
            }
            assert_eq!(
                graph.relation(b, a),
                Some(&relation.swapped()),
                "{b} and {a}: the swapped relation"
            );
        }
    }

    /// The pre-merge zones of the two merging pairs of the T, against the closed form of
    /// FINDINGS F-SWP33-1 (campaign `scenario-weaver-paths`), on two sizes of the T. The arc
    /// band of the left turn is the annulus `[e, e + w]` about its centre and meets the band
    /// `x in [0, w]` of `straight_nb`; the arc band of the right turn is the annulus
    /// `[c, e]` and meets the band of `straight_sb`. Each zone ends at the merge point,
    /// exactly: the merge frame starts at the point (`PairFrame::Merge`), and the zone and
    /// the frame must agree on a state at the point.
    #[test]
    fn t_junction_pre_merge_zones_in_closed_form_end_at_the_merge_point() {
        for (w, c, arm) in [(3.5, 2.0, 50.0), (3.0, 1.0, 40.0)] {
            let graph =
                compile(&RoadNetwork::t_junction(w, c, arm)).expect("the T-junction compiles");
            let (e, big, small) = (w + c, 1.5 * w + c, w / 2.0 + c);
            let through = arm + 2.0 * e;
            let rows = [
                (
                    "left_turn",
                    "straight_nb",
                    arm + big * (e / (e + w)).asin(),
                    through - (w * (3.0 * w + 2.0 * c)).sqrt(),
                ),
                (
                    "right_turn",
                    "straight_sb",
                    arm + small * (c / e).asin(),
                    through - (w * (w + 2.0 * c)).sqrt(),
                ),
            ];
            for (a, b, start_a, start_b) in rows {
                let what = |q: &str| format!("w={w} c={c}: {a} and {b}: {q}");
                let Some(&PairRelation::Merge { point_a, point_b }) = graph.relation(a, b) else {
                    panic!("{}", what("not a Merge"));
                };
                let (za, zb) = graph
                    .pre_merge_zones(a, b)
                    .unwrap_or_else(|| panic!("{}", what("no zones")));
                close(za.s.lo, start_a, &what("zone_a start"));
                close(zb.s.lo, start_b, &what("zone_b start"));
                assert_eq!(za.s.hi, point_a, "{}", what("zone_a end"));
                assert_eq!(zb.s.hi, point_b, "{}", what("zone_b end"));
                assert_eq!(
                    graph.conflict_zones(a, b),
                    Some((za, zb)),
                    "{}",
                    what("conflict")
                );
            }
        }
    }

    /// Each invalid lane network gives its own error.
    #[test]
    fn invalid_lane_networks_give_their_road_error() {
        fn lane(net: &LaneNetwork, id: &str) -> usize {
            net.lanes.iter().position(|l| l.id == id).unwrap()
        }
        type Case = (&'static str, fn(&mut LaneNetwork), RoadError);
        let cases: Vec<Case> = vec![
            (
                "gap between connected lanes",
                |net| {
                    let i = lane(net, "north_out");
                    net.lanes[i].centreline[0].start.y += 0.5;
                },
                RoadError::Gap {
                    from: "left_turn".into(),
                    to: "north_out".into(),
                    distance: 0.5,
                },
            ),
            (
                "unknown lane in a path",
                |net| net.paths[0].lanes[1] = "nowhere".into(),
                RoadError::UnknownLane {
                    referrer: "left_turn".into(),
                    lane: "nowhere".into(),
                },
            ),
            (
                "unknown successor",
                |net| {
                    let i = lane(net, "stem_in");
                    net.lanes[i].successors.push("nowhere".into());
                },
                RoadError::UnknownLane {
                    referrer: "stem_in".into(),
                    lane: "nowhere".into(),
                },
            ),
            (
                "path that is not connected",
                |net| net.paths[0].lanes = vec!["stem_in".into(), "north_out".into()],
                RoadError::NotConnected {
                    path: "left_turn".into(),
                    from: "stem_in".into(),
                    to: "north_out".into(),
                },
            ),
            (
                "path with no lanes",
                |net| net.paths[0].lanes.clear(),
                RoadError::EmptyPath("left_turn".into()),
            ),
            (
                "lane with no centreline",
                |net| net.lanes[0].centreline.clear(),
                RoadError::EmptyLane("stem_in".into()),
            ),
            (
                "two lanes with one name",
                |net| {
                    let copy = net.lanes[0].clone();
                    net.lanes.push(copy);
                },
                RoadError::Duplicate("stem_in".into()),
            ),
            (
                "two paths that share a lane in the middle only",
                |net| {
                    // Copies of `stem_in` and `north_out` before and after the `left_turn` arc.
                    for (from, id) in [("stem_in", "west_in"), ("north_out", "north_copy")] {
                        let mut copy = net.lanes[lane(net, from)].clone();
                        copy.id = id.into();
                        copy.successors = if from == "stem_in" {
                            vec!["left_turn".into()]
                        } else {
                            Vec::new()
                        };
                        net.lanes.push(copy);
                    }
                    let i = lane(net, "left_turn");
                    net.lanes[i].successors.push("north_copy".into());
                    net.paths.push(PathDef {
                        id: "middle_only".into(),
                        lanes: vec!["west_in".into(), "left_turn".into(), "north_copy".into()],
                    });
                },
                RoadError::SharedLaneInTheMiddle {
                    a: "left_turn".into(),
                    b: "middle_only".into(),
                },
            ),
        ];
        for (name, edit, expected) in cases {
            let RoadNetwork::Lanes(mut net) = RoadNetwork::t_junction(3.5, 2.0, 50.0) else {
                unreachable!()
            };
            edit(&mut net);
            match compile(&RoadNetwork::Lanes(net)) {
                Err(RoadError::Gap { from, to, distance }) => {
                    let RoadError::Gap {
                        from: f,
                        to: t,
                        distance: d,
                    } = &expected
                    else {
                        panic!("{name}: got a gap, expected {expected:?}");
                    };
                    assert_eq!((&from, &to), (f, t), "{name}");
                    close(distance, *d, name);
                }
                Err(err) => assert_eq!(err, expected, "{name}"),
                Ok(_) => panic!("{name}: compiled, expected {expected:?}"),
            }
        }

        let no_length = StraightRoadSpec {
            num_lanes: 1,
            lane_width: 3.5,
            lane_directions: vec![1],
            road_length: None,
        };
        assert_eq!(
            compile(&RoadNetwork::Straight(no_length)).err(),
            Some(RoadError::MissingRoadLength)
        );
    }
}
